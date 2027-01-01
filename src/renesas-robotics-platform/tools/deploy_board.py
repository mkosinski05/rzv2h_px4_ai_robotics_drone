#!/usr/bin/env python3
"""Unified CA55/CR8 board deployer — PR-U1 (docs/ca55-unified-deploy-plan.md rev4).

U1 contract (non-negotiables enforced here):
- Platform owns DECLARATIVE metadata (products/<p>.yaml `deploy:`) + this generic
  executor. Destructive orchestration stays in the product wrappers — both legs are
  DELEGATES (structured argv, never free-form shell):
    agent → board/ca55/deploy_ca55.sh deploy   (the product's hardened path)
    cr8   → the product's stamp-verified path (drone: prepare_board.sh cr8).
- Products with NO deploy.cr8 (WL in U1) fail CLOSED on cr8/all.
- `pack` is NOT implemented in U1 (exits non-zero).
- The agent closure checksum manifest, when declared, is VERIFIED before the first
  board mutation (before the delegate is invoked).
- Host/user/dry-run are forwarded EXPLICITLY per the yaml `forward:` map — a
  delegate is never invoked in a way that silently falls back to a default host.

Usage:
  deploy_board.py --product <drone|wl> --product-root <dir> <ca55|cr8|all|pack|stage-closure>
                  [--host H] [--user U] [--dry-run]
"""
import argparse, os, re, subprocess, sys

try:
    import yaml
except ImportError:
    sys.stderr.write("deploy_board: PyYAML required\n"); sys.exit(2)

SAFE_ARGV = re.compile(r'^[A-Za-z0-9_@%+=:,./-]+$')           # no shell metachars
SAFE_FWD = re.compile(r'^(argv:--[a-z][a-z0-9-]*|env:[A-Z][A-Z0-9_]*(=[A-Za-z0-9_./:-]+)?)$')
# Reject shell/interpreter delegates outright — ["sh","-c","id"] is token-safe but
# violates the declarative-only boundary.
INTERPRETER_DENY_RE = re.compile(
    r'^(sh|bash|dash|zsh|ksh|csh|fish|env|python[0-9.]*|perl[0-9.]*|ruby[0-9.]*|'
    r'node|nodejs|eval|exec|xargs|busybox)$')
SAFE_BIND = re.compile(r'^(rel:[A-Za-z0-9_./-]+|env:[A-Z][A-Z0-9_]*:[A-Za-z0-9_./-]+)$')

def die(msg, rc=1):
    sys.stderr.write(f"deploy_board: ERROR: {msg}\n"); sys.exit(rc)

def load_deploy(platform_root, product):
    path = os.path.join(platform_root, 'products', f'{product}.yaml')
    if not os.path.isfile(path):
        die(f"no such product manifest: {path}")
    doc = yaml.safe_load(open(path)) or {}
    dep = doc.get('deploy')
    if not isinstance(dep, dict):
        die(f"products/{product}.yaml has no `deploy:` section (U1 schema)")
    return dep

def validate_delegate(name, node):
    d = node.get('delegate')
    if not (isinstance(d, list) and d and all(isinstance(x, str) and SAFE_ARGV.match(x) for x in d)):
        die(f"deploy.{name}.delegate must be a non-empty argv list of safe tokens (declarative-only boundary)")
    if INTERPRETER_DENY_RE.match(os.path.basename(d[0])):
        die(f"deploy.{name}.delegate[0]='{d[0]}' is a shell/interpreter — named product scripts only")
    fwd = node.get('forward', {})
    if not isinstance(fwd, dict):
        die(f"deploy.{name}.forward must be a map")
    for k, v in fwd.items():
        if not (isinstance(v, str) and SAFE_FWD.match(v)):
            die(f"deploy.{name}.forward.{k}='{v}' is not argv:--flag or env:VAR[=fixed]")
    return d, fwd

def build_invocation(delegate, fwd, args):
    argv = list(delegate); env = {}
    mapping = {'host': args.host, 'user': args.user, 'dry_run': '1' if args.dry_run else None}
    for key, spec in fwd.items():
        val = mapping.get(key, None)
        if spec.startswith('env:'):
            body = spec[4:]
            if '=' in body:                      # fixed env (e.g. live gate)
                k, v = body.split('=', 1)
                if not args.dry_run: env[k] = v  # live-only gates not set on dry-run
            elif val is not None:
                env[body] = val
        elif spec.startswith('argv:'):
            flag = spec[5:]
            if key == 'dry_run':
                if args.dry_run: argv.append(flag)
            elif val is not None:
                argv.extend([flag, val])
    if args.host is None and 'host' in fwd:
        die("no --host given and the delegate forwards host explicitly — refusing a default-host deploy", 4)
    return argv, env

def check_product_rel_path(label, rel):
    if not isinstance(rel, str) or not rel or rel.startswith('/') or '..' in rel.split('/')        or not SAFE_ARGV.match(rel):
        die(f"{label} must be a safe product-relative path without '..': {rel!r}")


def check_manifest_rel(manifest_rel):
    check_product_rel_path('closure_manifest', manifest_rel)

def _hash_tree(root):
    import hashlib
    out = {}
    for r, _, files in os.walk(root):
        for f in files:
            fp = os.path.join(r, f)
            out[f] = hashlib.sha256(open(fp, 'rb').read()).hexdigest()
    return out  # basename -> sha256 (staged sets are flat by the wrapper contract)

def verify_closure(product_root, manifest_rel, binary_src=None, stage_delegate=None):
    check_manifest_rel(manifest_rel)
    manifest = os.path.join(product_root, manifest_rel)
    if not os.path.isfile(manifest):
        die(f"agent closure manifest declared but missing: {manifest} (run stage-closure at build time)", 5)
    r = subprocess.run(['sha256sum', '-c', '--quiet', os.path.basename(manifest)],
                       cwd=os.path.dirname(manifest), capture_output=True, text=True)
    if r.returncode != 0:
        die(f"agent closure manifest verification FAILED:\n{r.stdout}{r.stderr}", 5)
    # Bind the manifest to the EXACT binary the live delegate will re-stage and ship
    # (the manifest must prove the payload, not just a stale dir).
    if binary_src:
        check_product_rel_path('binary_src', binary_src)
        import hashlib
        src = os.path.join(product_root, binary_src)
        if not os.path.isfile(src):
            die(f"deploy.agent.binary_src missing: {src}", 5)
        h = hashlib.sha256(open(src, 'rb').read()).hexdigest()
        base = os.path.basename(src)
        want = None
        for line in open(manifest):
            parts = line.split()
            if len(parts) >= 2 and os.path.basename(parts[-1]) == base:
                want = parts[0]; break
        if want is None:
            die(f"closure manifest has no entry for binary '{base}'", 5)
        if h != want:
            die(f"binary_src {binary_src} sha256 != stamped closure entry (source drifted since stage-closure)", 5)
    # EXACT-SET payload proof: re-run the delegate's own `stage`
    # contract into a FRESH temp dir and require the staged set to equal the stamped
    # manifest EXACTLY — same basenames, same hashes. This proves the precise payload
    # the deploy leg will re-stage right now: drifted file => hash mismatch; removed
    # file => missing; NEW file matching the wrapper's glob => UNMANIFESTED payload.
    if stage_delegate:
        import tempfile, shutil
        binary_base = os.path.basename(binary_src) if binary_src else None
        want = {}
        for line in open(manifest):
            parts = line.split()
            if len(parts) >= 2:
                want[os.path.basename(parts[-1])] = parts[0]
        lib_want = {b: h for b, h in want.items() if b != binary_base}
        tmpd = tempfile.mkdtemp(prefix='closure_verify_')
        try:
            r = subprocess.run([stage_delegate[0], 'stage', tmpd], cwd=product_root,
                               capture_output=True, text=True)
            if r.returncode != 0:
                die(f"delegate stage contract failed during verification rc={r.returncode}:\n"
                    f"{r.stdout[-400:]}{r.stderr[-400:]}", 5)
            got = _hash_tree(tmpd)
        finally:
            shutil.rmtree(tmpd, ignore_errors=True)
        extra = sorted(set(got) - set(lib_want))
        missing = sorted(set(lib_want) - set(got))
        drift = sorted(b for b in set(got) & set(lib_want) if got[b] != lib_want[b])
        if extra:
            die(f"UNMANIFESTED live payload — delegate would ship unstamped file(s): {extra} "
                f"(re-run stage-closure to re-stamp deliberately)", 5)
        if missing:
            die(f"stamped closure file(s) MISSING from the current delegate payload: {missing}", 5)
        if drift:
            die(f"live payload drifted since stage-closure: {drift}", 5)
        print(f"[deploy_board] EXACT payload proof: fresh-staged set == manifest ({len(lib_want)} libs)")
    print(f"[deploy_board] closure manifest VERIFIED (binary bind + exact staged set): {manifest_rel}")

def run_delegate(label, argv, env, product_root, dry, delegate_has_dry_run=False):
    env_str = ' '.join(f'{k}={v}' for k, v in sorted(env.items()))
    print(f"[deploy_board] {label} delegate: cd {product_root} && {env_str} {' '.join(argv)}".rstrip())
    if dry and not delegate_has_dry_run:
        # Delegate has no native dry-run (e.g. deploy_ca55.sh) — print-only.
        print("[deploy_board] DRY-RUN (invocation-level ONLY — delegate has no native "
              "dry-run; this is NOT an exact deploy action plan)"); return
    if dry:
        # Delegate supports --dry-run (already appended to argv): EXECUTE it so the
        # golden diff shows the delegate's OWN action plan (drone cr8/all
        # golden must include the drone-data seed actions, not just the bins).
        print("[deploy_board] DRY-RUN: executing delegate's native dry-run")
        if not os.path.isfile(os.path.join(product_root, argv[0])):
            print(f"[deploy_board] (delegate script not present under {product_root} — invocation-level dry-run only)")
            return
    full = dict(os.environ); full.update(env)
    r = subprocess.run(argv, cwd=product_root, env=full)
    if r.returncode != 0:
        die(f"{label} delegate failed rc={r.returncode}", r.returncode)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--product', required=True)
    ap.add_argument('--product-root', required=True)
    ap.add_argument('--host'); ap.add_argument('--user')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('mode', choices=['ca55', 'cr8', 'all', 'pack', 'stage-closure', 'verify'])
    args = ap.parse_args()
    platform_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    dep = load_deploy(platform_root, args.product)

    if args.mode == 'pack':
        sys.stderr.write("deploy_board: pack is not implemented in U1 (see plan rev2 §pack)\n")
        sys.exit(2)

    agent = dep.get('agent') or die("deploy.agent section required")
    for k in ('binary_dest', 'libs_dest', 'service'):
        if not isinstance(agent.get(k), str): die(f"deploy.agent.{k} required (string)")

    if args.mode == 'stage-closure':
        d, fwd = validate_delegate('agent', agent)
        man_rel = agent.get('closure_manifest') or die("deploy.agent.closure_manifest required for stage-closure")
        check_manifest_rel(man_rel)
        man_abs = os.path.join(args.product_root, man_rel)
        closure_rel = os.path.join(os.path.dirname(man_rel), 'agent_closure')
        closure_abs_pre = os.path.join(args.product_root, closure_rel)
        if not args.dry_run and os.path.isdir(closure_abs_pre):
            import shutil
            shutil.rmtree(closure_abs_pre)   # fresh dir: stale files must not pollute the stamp
        stage_argv = [d[0], 'stage', closure_rel]
        run_delegate('stage-closure', stage_argv, {}, args.product_root, args.dry_run)
        if not args.dry_run:
            import hashlib
            closure_abs = os.path.join(args.product_root, closure_rel)
            if not os.path.isdir(closure_abs):
                die(f"stage produced no closure dir: {closure_abs}", 6)
            entries = []
            for root, _, files in os.walk(closure_abs):
                for f in sorted(files):
                    fp = os.path.join(root, f)
                    rel = os.path.relpath(fp, os.path.dirname(man_abs))
                    h = hashlib.sha256(open(fp, 'rb').read()).hexdigest()
                    entries.append(f"{h}  {rel}")
            if not entries:
                die("staged closure is EMPTY — refusing to stamp", 6)
            bs = agent.get('binary_src')
            if bs:
                check_product_rel_path('binary_src', bs)
                src = os.path.join(args.product_root, bs)
                if not os.path.isfile(src):
                    die(f"binary_src missing at stage-closure: {src}", 6)
                hb = hashlib.sha256(open(src, 'rb').read()).hexdigest()
                rel = os.path.relpath(src, os.path.dirname(man_abs))
                entries.append(f"{hb}  {rel}")
            with open(man_abs, 'w') as fh:
                fh.write('\n'.join(sorted(entries)) + '\n')
            print(f"[deploy_board] closure manifest STAMPED at declared path: {man_rel} ({len(entries)} files)")
        return

    if args.mode == 'all':
        # PREFLIGHT: 'all' must fail-closed BEFORE any CA55
        # verification or delegate execution when the product has no CR8 delegate —
        # otherwise the CA55 leg would mutate the board and THEN fail on cr8.
        if not dep.get('cr8'):
            die(f"product '{args.product}' has no stamp-verified CR8 delegate (deploy.cr8 absent) — "
                f"refusing 'all' BEFORE the CA55 leg (no partial mutation)", 3)

    if args.mode == 'verify':
        # Read-only: the FULL ca55 closure verification (manifest + binary bind +
        # exact fresh-stage set) with NO deploy delegate — board never touched.
        d, fwd = validate_delegate('agent', agent)
        man = agent.get('closure_manifest') or die("deploy.agent.closure_manifest required for verify")
        verify_closure(args.product_root, man, agent.get('binary_src'), d)
        print("[deploy_board] verify: OK (no deploy performed)")
        return

    if args.mode in ('ca55', 'all'):
        d, fwd = validate_delegate('agent', agent)
        # ORDER: host/forwarding refusal (rc=4) comes FIRST —
        # before any closure verification or stage-delegate execution; the closure
        # verify still runs BEFORE the actual deploy delegate.
        argv, env = build_invocation(d, fwd, args)
        man = agent.get('closure_manifest')
        if man:
            if args.dry_run:
                print(f"[deploy_board] would VERIFY closure manifest BEFORE mutation: {man}")
            else:
                verify_closure(args.product_root, man, agent.get('binary_src'), d)
        has_dry = str(fwd.get('dry_run', '')).startswith('argv:')
        run_delegate('ca55-agent', argv, env, args.product_root, args.dry_run, has_dry)

    if args.mode in ('cr8', 'all'):
        cr8 = dep.get('cr8')
        if not cr8:
            die(f"product '{args.product}' has no stamp-verified CR8 delegate (deploy.cr8 absent) — refusing cr8/all", 3)
        d, fwd = validate_delegate('cr8', cr8)
        argv, env = build_invocation(d, fwd, args)
        has_dry = str(fwd.get('dry_run', '')).startswith('argv:')
        run_delegate('cr8', argv, env, args.product_root, args.dry_run, has_dry)

if __name__ == '__main__':
    main()
