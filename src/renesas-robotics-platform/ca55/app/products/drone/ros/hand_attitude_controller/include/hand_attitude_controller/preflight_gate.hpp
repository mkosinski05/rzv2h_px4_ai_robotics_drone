// Preflight result-file content validation (D10). Pure, no ROS deps — the node does the
// filesystem checks (perms, mtime) and feeds the file CONTENT here. Kept pure so the exact
// JSON the script emits can be unit-tested (test_preflight.cpp).
//
// The result-file is a flat-ish JSON object with one level of nesting under "expected"/"actual":
//   { "result":"pass", "generated_unix_ms":N, "expires_unix_ms":N,
//     "target_system":N, "target_component":N,
//     "expected":{...}, "actual":{ "COM_OF_LOSS_T":N, "COM_OBL_RC_ACT":N, ["RC_MAP_AUX1":N] } }
// We resolve dotted paths ("actual.COM_OF_LOSS_T") with a brace-matching scalar extractor so a
// nested key cannot be confused with a flat literal key (the bug a flat substring search had).
#pragma once

#include <cmath>
#include <cstdint>
#include <string>

namespace hand_attitude_controller {

struct PreflightExpect {
  double now_unix_ms{0.0};   // node's current time, for the expiry check
  int    target_system{1};
  int    target_component{1};
  double com_of_loss_t{0.5};
  int    com_obl_rc_act{7};
  bool   check_aux1{false};
  int    rc_map_aux1{9};
};

enum class PreflightReject : uint8_t {
  ok = 0,
  parse,            // result-file unparseable / required field missing
  result_not_pass,  // "result" != "pass"
  expired,          // now > expires_unix_ms
  target_mismatch,  // target_system/component != node's mavlink_ids target
  value_mismatch,   // a param actual != expected
};

struct PreflightVerdict {
  bool ok{false};
  PreflightReject reason{PreflightReject::parse};
};

namespace pf_detail {

inline void skip_ws(const std::string& s, size_t& i) {
  while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r')) ++i;
}

// End (one past) of the value starting at vs: brace/bracket-matched for {}/[], quote-matched
// for strings, else up to the next , } ] or whitespace.
inline size_t value_end(const std::string& s, size_t vs) {
  if (vs >= s.size()) return vs;
  const char ch = s[vs];
  if (ch == '{' || ch == '[') {
    const char open = ch, close = (ch == '{') ? '}' : ']';
    int depth = 0;
    bool instr = false;
    for (size_t i = vs; i < s.size(); ++i) {
      const char c = s[i];
      if (instr) { if (c == '\\') { ++i; continue; } if (c == '"') instr = false; continue; }
      if (c == '"') { instr = true; continue; }
      if (c == open) ++depth;
      else if (c == close) { if (--depth == 0) return i + 1; }
    }
    return s.size();
  }
  if (ch == '"') {
    for (size_t i = vs + 1; i < s.size(); ++i) {
      if (s[i] == '\\') { ++i; continue; }
      if (s[i] == '"') return i + 1;
    }
    return s.size();
  }
  size_t i = vs;
  while (i < s.size() && s[i] != ',' && s[i] != '}' && s[i] != ']' &&
         s[i] != '\n' && s[i] != '\r' && s[i] != ' ' && s[i] != '\t') ++i;
  return i;
}

// Find a DIRECT child member "key" of the object whose '{' is at obj_start. Iterates members
// at depth 1 only, skipping over nested object/array/string values via value_end — so a key
// buried inside a nested object can never be mistaken for a top-level member (depth-aware,
// closes the nested-decoy admit bug). On success returns the value range [vs, ve).
inline bool find_member(const std::string& s, size_t obj_start,
                        const std::string& key, size_t& vs, size_t& ve) {
  if (obj_start >= s.size() || s[obj_start] != '{') return false;
  size_t i = obj_start + 1;
  while (i < s.size()) {
    skip_ws(s, i);
    if (i >= s.size() || s[i] == '}') return false;  // end of object, key absent
    if (s[i] != '"') return false;                   // members must be "key": value
    // Parse the member name (handle backslash escapes inside the quotes).
    const size_t kstart = i + 1;
    size_t kend = kstart;
    while (kend < s.size() && s[kend] != '"') { if (s[kend] == '\\') ++kend; ++kend; }
    if (kend >= s.size()) return false;
    const std::string member = s.substr(kstart, kend - kstart);
    i = kend + 1;
    skip_ws(s, i);
    if (i >= s.size() || s[i] != ':') return false;
    ++i;
    skip_ws(s, i);
    const size_t v = i;
    const size_t e = value_end(s, v);
    if (member == key) { vs = v; ve = e; return true; }
    // Skip this value and the following comma, continue with the next direct member.
    i = e;
    skip_ws(s, i);
    if (i < s.size() && s[i] == ',') ++i;
  }
  return false;
}

// Resolve a dotted path to its value range [vs, ve), descending only through direct children.
inline bool resolve(const std::string& s, const std::string& path, size_t& vs, size_t& ve) {
  // Document root: the first top-level '{'.
  size_t root = 0;
  skip_ws(s, root);
  if (root >= s.size() || s[root] != '{') return false;

  size_t cur_obj = root;
  size_t pos = 0;
  while (true) {
    const size_t dot = path.find('.', pos);
    const std::string seg = (dot == std::string::npos) ? path.substr(pos)
                                                       : path.substr(pos, dot - pos);
    size_t v, e;
    if (!find_member(s, cur_obj, seg, v, e)) return false;
    if (dot == std::string::npos) { vs = v; ve = e; return true; }
    if (v >= s.size() || s[v] != '{') return false;  // non-final segment must be an object
    cur_obj = v;
    pos = dot + 1;
  }
}

// Strict number parse (fail-closed): the value token must parse ENTIRELY as a finite double.
// Rejects trailing junk ("0.5x" → reject) and non-finite ("Infinity"/"NaN" → reject) so a
// malformed/poisoned field cannot slip past expiry or value checks.
inline bool get_number(const std::string& s, const std::string& path, double& out) {
  size_t vs, ve;
  if (!resolve(s, path, vs, ve)) return false;
  const std::string tok = s.substr(vs, ve - vs);
  if (tok.empty()) return false;
  size_t consumed = 0;
  try { out = std::stod(tok, &consumed); } catch (...) { return false; }
  if (consumed != tok.size()) return false;  // trailing characters → malformed
  if (!std::isfinite(out)) return false;      // Infinity / NaN → fail-closed
  return true;
}

inline bool get_string(const std::string& s, const std::string& path, std::string& out) {
  size_t vs, ve;
  if (!resolve(s, path, vs, ve)) return false;
  if (s[vs] != '"' || ve < vs + 2) return false;
  out = s.substr(vs + 1, ve - vs - 2);
  return true;
}

}  // namespace pf_detail

inline PreflightVerdict validate_preflight_json(const std::string& s, const PreflightExpect& e) {
  using namespace pf_detail;
  PreflightVerdict v;

  std::string result;
  if (!get_string(s, "result", result)) { v.reason = PreflightReject::parse; return v; }
  if (result != "pass") { v.reason = PreflightReject::result_not_pass; return v; }

  double gen_ms = 0.0, exp_ms = 0.0;
  if (!get_number(s, "generated_unix_ms", gen_ms) ||
      !get_number(s, "expires_unix_ms", exp_ms)) {
    v.reason = PreflightReject::parse;
    return v;
  }
  if (!(e.now_unix_ms <= exp_ms)) { v.reason = PreflightReject::expired; return v; }

  double tsys = 0.0, tcomp = 0.0;
  if (!get_number(s, "target_system", tsys) ||
      !get_number(s, "target_component", tcomp)) {
    v.reason = PreflightReject::parse;
    return v;
  }
  if (static_cast<int>(std::lround(tsys)) != e.target_system ||
      static_cast<int>(std::lround(tcomp)) != e.target_component) {
    v.reason = PreflightReject::target_mismatch;
    return v;
  }

  double of_loss = 0.0, obl_act = 0.0;
  if (!get_number(s, "actual.COM_OF_LOSS_T", of_loss) ||
      !get_number(s, "actual.COM_OBL_RC_ACT", obl_act)) {
    v.reason = PreflightReject::parse;
    return v;
  }
  if (std::fabs(of_loss - e.com_of_loss_t) > 1e-3 ||
      static_cast<int>(std::lround(obl_act)) != e.com_obl_rc_act) {
    v.reason = PreflightReject::value_mismatch;
    return v;
  }

  if (e.check_aux1) {
    double aux = 0.0;
    if (!get_number(s, "actual.RC_MAP_AUX1", aux)) { v.reason = PreflightReject::parse; return v; }
    if (static_cast<int>(std::lround(aux)) != e.rc_map_aux1) {
      v.reason = PreflightReject::value_mismatch;
      return v;
    }
  }

  v.ok = true;
  v.reason = PreflightReject::ok;
  return v;
}

inline const char* preflight_reject_name(PreflightReject r) {
  switch (r) {
    case PreflightReject::ok:              return "ok";
    case PreflightReject::parse:           return "parse";
    case PreflightReject::result_not_pass: return "result_not_pass";
    case PreflightReject::expired:         return "expired";
    case PreflightReject::target_mismatch: return "target_mismatch";
    case PreflightReject::value_mismatch:  return "value_mismatch";
  }
  return "?";
}

}  // namespace hand_attitude_controller
