// Preflight result-file content validation (D10). Drives the pure validator with the EXACT
// nested-JSON shape preflight_hand_attitude.py emits (regression for the flat-key-search bug
// where the node never matched the nested "actual.*" values).
#include <gtest/gtest.h>

#include <string>

#include "hand_attitude_controller/preflight_gate.hpp"

namespace hac = hand_attitude_controller;

namespace {
// Mirrors scripts/preflight_hand_attitude.py json.dumps(..., indent=2) output.
std::string script_json(const std::string& result, long gen_ms, long exp_ms,
                        int tsys, int tcomp, double com_of_loss, int com_obl,
                        bool with_aux1, int aux1) {
  std::string s = "{\n";
  s += "  \"script_version\": \"pr1-1\",\n";
  s += "  \"result\": \"" + result + "\",\n";
  s += "  \"generated_unix_ms\": " + std::to_string(gen_ms) + ",\n";
  s += "  \"expires_unix_ms\": " + std::to_string(exp_ms) + ",\n";
  s += "  \"mavlink_url\": \"udp:0.0.0.0:14550\",\n";
  s += "  \"target_system\": " + std::to_string(tsys) + ",\n";
  s += "  \"target_component\": " + std::to_string(tcomp) + ",\n";
  s += "  \"expected\": {\n    \"COM_OF_LOSS_T\": 0.5,\n    \"COM_OBL_RC_ACT\": 7";
  if (with_aux1) s += ",\n    \"RC_MAP_AUX1\": 9";
  s += "\n  },\n";
  s += "  \"actual\": {\n";
  s += "    \"COM_OF_LOSS_T\": " + std::to_string(com_of_loss) + ",\n";
  s += "    \"COM_OBL_RC_ACT\": " + std::to_string(com_obl);
  if (with_aux1) s += ",\n    \"RC_MAP_AUX1\": " + std::to_string(aux1);
  s += "\n  }\n}";
  return s;
}

hac::PreflightExpect expect(double now_ms, bool aux1 = false) {
  hac::PreflightExpect e;
  e.now_unix_ms = now_ms;
  e.target_system = 1;
  e.target_component = 1;
  e.com_of_loss_t = 0.5;
  e.com_obl_rc_act = 7;
  e.check_aux1 = aux1;
  e.rc_map_aux1 = 9;
  return e;
}
}  // namespace

TEST(Preflight, AcceptsScriptOutput) {
  const std::string j = script_json("pass", 1000, 31000, 1, 1, 0.5, 7, false, 9);
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_TRUE(v.ok) << "reason=" << hac::preflight_reject_name(v.reason);
}

TEST(Preflight, AcceptsAux1) {
  const std::string j = script_json("pass", 1000, 31000, 1, 1, 0.5, 7, true, 9);
  const auto v = hac::validate_preflight_json(j, expect(5000, /*aux1=*/true));
  EXPECT_TRUE(v.ok) << "reason=" << hac::preflight_reject_name(v.reason);
}

TEST(Preflight, RejectsResultFail) {
  const std::string j = script_json("fail", 1000, 31000, 1, 1, 0.5, 7, false, 9);
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::result_not_pass);
}

TEST(Preflight, RejectsExpired) {
  const std::string j = script_json("pass", 1000, 31000, 1, 1, 0.5, 7, false, 9);
  const auto v = hac::validate_preflight_json(j, expect(40000));  // now past expires
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::expired);
}

TEST(Preflight, RejectsWrongTarget) {
  // Result-file from a different link (target_system=2) must not admit.
  const std::string j = script_json("pass", 1000, 31000, 2, 1, 0.5, 7, false, 9);
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::target_mismatch);
}

TEST(Preflight, RejectsWrongValue) {
  const std::string j = script_json("pass", 1000, 31000, 1, 1, /*COM_OF_LOSS_T=*/1.0, 7, false, 9);
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::value_mismatch);
}

TEST(Preflight, RejectsWrongObl) {
  const std::string j = script_json("pass", 1000, 31000, 1, 1, 0.5, /*COM_OBL_RC_ACT=*/0, false, 9);
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::value_mismatch);
}

TEST(Preflight, Aux1MismatchRejected) {
  const std::string j = script_json("pass", 1000, 31000, 1, 1, 0.5, 7, true, /*RC_MAP_AUX1=*/5);
  const auto v = hac::validate_preflight_json(j, expect(5000, /*aux1=*/true));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::value_mismatch);
}

TEST(Preflight, GarbageRejected) {
  const auto v = hac::validate_preflight_json("not json at all", expect(5000));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::parse);
}

// The nested "actual.COM_OF_LOSS_T" must NOT be satisfiable by a flat top-level key of the
// same dotted name (guards the resolver against the original flat-search bug).
TEST(Preflight, NestedPathNotConfusedByFlatKey) {
  std::string j = "{ \"result\":\"pass\", \"generated_unix_ms\":1, \"expires_unix_ms\":99999,";
  j += " \"target_system\":1, \"target_component\":1,";
  j += " \"actual.COM_OF_LOSS_T\": 0.5, \"actual.COM_OBL_RC_ACT\": 7 }";  // flat decoys only
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_FALSE(v.ok);  // no real "actual" object → parse failure, not a false accept
  EXPECT_EQ(v.reason, hac::PreflightReject::parse);
}

// A nested DECOY object carrying a full valid record must NOT admit: the real top-level
// "result" is "fail" and the depth-aware resolver must read THAT, not the decoy's.
TEST(Preflight, NestedObjectDecoyNotAdmitted) {
  std::string j = "{";
  j += "\"decoy\":{\"result\":\"pass\",\"generated_unix_ms\":1,\"expires_unix_ms\":99999,";
  j += "\"target_system\":1,\"target_component\":1,";
  j += "\"actual\":{\"COM_OF_LOSS_T\":0.5,\"COM_OBL_RC_ACT\":7}},";
  j += "\"result\":\"fail\",\"generated_unix_ms\":1,\"expires_unix_ms\":99999,";
  j += "\"target_system\":1,\"target_component\":1,";
  j += "\"actual\":{\"COM_OF_LOSS_T\":0.5,\"COM_OBL_RC_ACT\":7}}";
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::result_not_pass);  // read top-level "fail", not decoy
}

// Strict number parse: trailing junk must fail-closed, not silently parse the prefix.
TEST(Preflight, RejectsTrailingJunkNumber) {
  std::string j = "{\"result\":\"pass\",\"generated_unix_ms\":1,\"expires_unix_ms\":99999,";
  j += "\"target_system\":1,\"target_component\":1,";
  j += "\"actual\":{\"COM_OF_LOSS_T\":0.5x,\"COM_OBL_RC_ACT\":7}}";
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::parse);
}

// Non-finite expiry must NOT pass the "now <= expires" check.
TEST(Preflight, RejectsInfiniteExpiry) {
  std::string j = "{\"result\":\"pass\",\"generated_unix_ms\":1,\"expires_unix_ms\":Infinity,";
  j += "\"target_system\":1,\"target_component\":1,";
  j += "\"actual\":{\"COM_OF_LOSS_T\":0.5,\"COM_OBL_RC_ACT\":7}}";
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::parse);  // expires unparseable → parse, not accept
}

TEST(Preflight, RejectsNaNValue) {
  std::string j = "{\"result\":\"pass\",\"generated_unix_ms\":1,\"expires_unix_ms\":99999,";
  j += "\"target_system\":1,\"target_component\":1,";
  j += "\"actual\":{\"COM_OF_LOSS_T\":NaN,\"COM_OBL_RC_ACT\":7}}";
  const auto v = hac::validate_preflight_json(j, expect(5000));
  EXPECT_FALSE(v.ok);
  EXPECT_EQ(v.reason, hac::PreflightReject::parse);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
