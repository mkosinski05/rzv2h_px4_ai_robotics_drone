#!/usr/bin/env python3
import sys, os, subprocess

def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    translator_root = os.path.normpath(os.path.join(script_dir, '..', '..'))
    run_py = os.path.join(translator_root, 'run.py')

    args = sys.argv[1:]
    f_in_onnx = None
    f_out_prefix = None
    f_in_prepost = None
    i = 0
    while i < len(args):
        a = args[i]
        if a == '-f_in_onnx' and i+1 < len(args):
            f_in_onnx = args[i+1]; i += 2; continue
        if a == '-f_out_prefix' and i+1 < len(args):
            f_out_prefix = args[i+1]; i += 2; continue
        if a == '-f_in_prepost' and i+1 < len(args):
            f_in_prepost = args[i+1]; i += 2; continue
        if a.startswith('-') and i+1 < len(args) and not args[i+1].startswith('-'):
            i += 2; continue
        i += 1

    if not f_out_prefix:
        print('[WRAPPER] ERROR: -f_out_prefix not found in args', file=sys.stderr)
        sys.exit(1)
    if not os.path.exists(run_py):
        print(f'[WRAPPER] ERROR: run.py not found: {run_py}', file=sys.stderr)
        sys.exit(1)

    # TVM passes a path for f_out_prefix like "./temp/.../out"
    # run.py expects a simple name like "out" and puts it in output/out/
    out_dir = os.path.dirname(os.path.abspath(f_out_prefix))
    run_prefix = os.path.basename(f_out_prefix)

    # Convert inputs to absolute paths since we will change cwd
    if f_in_onnx: f_in_onnx = os.path.abspath(f_in_onnx)
    if f_in_prepost: f_in_prepost = os.path.abspath(f_in_prepost)

    # run.py expects cwd to be the PARENT of DRP-AI_Translator
    cwd_dir = os.path.dirname(translator_root)

    cmd = [sys.executable, run_py, run_prefix, '--check_operator', 'False']
    if f_in_onnx:
        import shutil
        shutil.copy2(f_in_onnx, '/work/debug_model.onnx')
        cmd.extend(['--onnx', f_in_onnx])
    if f_in_prepost and os.path.exists(f_in_prepost):
        import shutil
        shutil.copy2(f_in_prepost, '/work/debug_prepost.yaml')
        cmd.extend(['--prepost', f_in_prepost])

    print(f'[WRAPPER] Converting stp4 args to run.py')
    print(f'[WRAPPER] Executing: {" ".join(cmd)}')
    env = os.environ.copy()
    env['PYTHONPATH'] = translator_root + ':' + env.get('PYTHONPATH', '')
    
    with open('/work/translator_error.log', 'w') as f:
        f.write(f"Executing: {' '.join(cmd)}\n")
        f.flush()
        result = subprocess.run(cmd, cwd=cwd_dir, env=env, stdout=f, stderr=subprocess.STDOUT)
    
    if result.returncode != 0:
        with open('/work/translator_error.log', 'r') as f:
            print(f.read(), file=sys.stderr)
        sys.exit(result.returncode)

    # If successful, copy files from cwd_dir/output/<run_prefix>/ to out_dir
    import shutil
    run_output_dir = os.path.join(cwd_dir, 'output', run_prefix)
    if os.path.exists(run_output_dir):
        os.makedirs(out_dir, exist_ok=True)
        for filename in os.listdir(run_output_dir):
            src = os.path.join(run_output_dir, filename)
            dst = os.path.join(out_dir, filename)
            shutil.copy2(src, dst)
            print(f'[WRAPPER] Copied {filename} to {out_dir}')
    else:
        print(f'[WRAPPER] WARNING: Expected output dir {run_output_dir} not found!')

    sys.exit(0)

if __name__ == '__main__':
    main()
