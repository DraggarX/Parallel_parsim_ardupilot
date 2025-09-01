import matlab.engine
import os
import socket
import glob
import subprocess
import time

def find_free_port(start_port):
    port = start_port
    while True:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            try:
                s.bind(('127.0.0.1', port))
                return port
            except OSError:
                port += 1

def udp_port_test(port, timeout=2):
    """
    Tests the ability to send and receive UDP packets on the specified port.
    Returns True if the exchange is successful, False otherwise.
    """
    test_message = b"MATLAB_UDP_TEST"
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('127.0.0.1', port))
        sock.settimeout(timeout)
        sock.sendto(test_message, ('127.0.0.1', port))
        data, addr = sock.recvfrom(1024)
        sock.close()
        if data == test_message:
            print(f"UDP test on port {port} successful.")
            return True
        else:
            print(f"UDP test: unexpected data received on port {port}.")
            return False
    except Exception as e:
        print(f"UDP test failed on port {port}: {e}")
        return False

def run_ardupilot_in_wsl(port, instance):
    for i in range(3):
        time.sleep(1)
        print(3-i, "seconds left before ArduPilot start (instance", instance, ")")
    
    # Create a separate directory for each ArduPilot instance
    ardupilot_dir = f"/home/emme/ardupilot_instance_{instance}"
    sitl_port = 9002 + instance
    
    # Clean up temporary directories to avoid conflicts
    cleanup_cmd = [
        'wsl', 'bash', '-c',
        f'rm -rf /tmp/ardupilot_instance_{instance}'
    ]
    subprocess.run(cleanup_cmd, capture_output=True)
    
    # Command to create ArduPilot copy (if it doesn't exist)
    setup_cmd = [
        'wsl', 'bash', '-c',
        f'if [ ! -d "{ardupilot_dir}" ]; then cp -r /home/emme/ardupilot_git/ardupilot {ardupilot_dir}; fi'
    ]
    subprocess.run(setup_cmd, capture_output=True)
    
    # Launch ArduPilot with MAVProxy, but with settings to prevent autonomous operation
    cmd = [
        'wsl', 'bash', '-c',
        f'cd {ardupilot_dir} && xterm -hold -e "Tools/autotest/sim_vehicle.py -v plane -I {instance} -l 56.096845,35.881873,240,30 --map --console -m --out=udp:127.0.0.1:{port} --use-dir=/tmp/ardupilot_instance_{instance} -C --no-rebuild"'
    ]
    subprocess.Popen(cmd)
    print(f'ArduPilot launched on port {port} with instance {instance} (directory: {ardupilot_dir})')

def find_pnet_references(eng, model_name):
    print(f"[FindPnet] Searching for pnet references in InitFcn/StartFcn/StopFcn and model functions {model_name}")
    for fcn in ['InitFcn', 'StartFcn', 'StopFcn']:
        val = eng.get_param(model_name, fcn)
        if val and 'pnet' in val:
            print(f"[FindPnet] Found pnet reference in {fcn} of model: {val}")
    blocks = eng.find_system(model_name)
    for blk in blocks:
        for fcn in ['InitFcn', 'StartFcn', 'StopFcn']:
            try:
                val = eng.get_param(blk, fcn)
                if val and 'pnet' in val:
                    print(f"[FindPnet] Found pnet reference in {fcn} of block {blk}: {val}")
            except Exception:
                pass
    matlab_funcs = eng.find_system(model_name, 'BlockType', 'MATLABFcn')
    if len(matlab_funcs) > 0:
        print(f"[FindPnet] Found MATLAB Function blocks (check their code for pnet calls):")
        for blk in matlab_funcs:
            print(f"  {blk}")
    sfuncs = eng.find_system(model_name, 'BlockType', 'S-Function')
    if len(sfuncs) > 0:
        print(f"[FindPnet] Found S-Function blocks (check their code for pnet calls):")
        for blk in sfuncs:
            print(f"  {blk}")
    print("[FindPnet] Search completed.")

def find_hardcoded_model_refs(model_name, model_path, eng):
    print(f"[HardRef] Searching for hardcoded references to model name/path '{model_name}' and '{model_path}'")
    for fcn in ['InitFcn', 'StartFcn', 'StopFcn']:
        val = eng.get_param(model_name, fcn)
        if val and (model_name in val or model_path in val):
            print(f"[HardRef] Found hardcoded reference in {fcn} of model: {val}")
    blocks = eng.find_system(model_name)
    for blk in blocks:
        for fcn in ['InitFcn', 'StartFcn', 'StopFcn', 'MaskInitialization']:
            try:
                val = eng.get_param(blk, fcn)
                if val and (model_name in val or model_path in val):
                    print(f"[HardRef] Found hardcoded reference in {fcn} of block {blk}: {val}")
            except Exception:
                pass
    krechet_dir = os.path.join(os.path.dirname(__file__), 'Model', 'krechet')
    mfiles = glob.glob(os.path.join(krechet_dir, '*.m'))
    for mfile in mfiles:
        with open(mfile, 'r', encoding='utf-8', errors='ignore') as f:
            lines = f.readlines()
        for i, line in enumerate(lines):
            if model_name in line or model_path in line:
                print(f"[HardRef] In {mfile}, line {i+1}: {line.strip()}")
    print("[HardRef] Search completed.")

def auto_restore_library_links(eng, model_name):
    print(f"[AutoRestore] Searching and restoring disabled library links in model {model_name}")
    blocks = eng.find_system(model_name, 'FollowLinks', 'on', 'LookUnderMasks', 'all', 'LinkStatus', 'inactive')
    if len(blocks) == 0:
        print("[AutoRestore] No disabled library links found.")
        return
    for blk in blocks:
        try:
            eng.restore_link(blk, nargout=0)
            print(f"[AutoRestore] Restored link for block: {blk}")
        except Exception as e:
            print(f"[AutoRestore] Failed to restore link for block {blk}: {e}")
    print(f"[AutoRestore] Restored {len(blocks)} library link(s).")

# === Parameters ===
NUM_EXPERIMENTS = 2  # Number of parallel launches
BASE_PORT = 14552
MODEL = 'KRECHET__47_upd'
KRECHET_DIR = os.path.join(os.path.dirname(__file__), 'Model', 'krechet')


def main():
    ports = [BASE_PORT + i for i in range(NUM_EXPERIMENTS)]

    # 1. Launch MATLAB Engine and prepare model
    print("Launching MATLAB and preparing model...")
    eng = matlab.engine.start_matlab("-nodesktop -nosplash")
    eng.cd(KRECHET_DIR, nargout=0)
    eng.addpath(eng.genpath(KRECHET_DIR), nargout=0)
    eng.eval("run('krechet_new_30ms.m')", nargout=0)

    # 2. Launch ArduPilot
    print("Launching ArduPilot...")
    for i, port in enumerate(ports):
        run_ardupilot_in_wsl(port, i)
        time.sleep(2)  # Pause between launches
    
    # Wait for full ArduPilot initialization
    print("Waiting for ArduPilot initialization...")
    time.sleep(10)  # Increased wait time

    # 3. Form SimulationInput and launch parsim
    print("Forming SimulationInput and launching parsim...")
    eng.eval(f"in(1:{NUM_EXPERIMENTS}) = Simulink.SimulationInput('{MODEL}');", nargout=0)
    for i, port in enumerate(ports):
        # UDP communication with MAVProxy: MATLAB listens on ports 14552+i (where ArduPilot sends via MAVProxy)
        # MATLAB sends data back to ports 14552+i
        eng.eval(f"in({i+1}) = in({i+1}).setVariable('port', {port});", nargout=0)
        eng.eval(f"in({i+1}) = in({i+1}).setVariable('ardupilot_ip', '127.0.0.1');", nargout=0)
        eng.eval(f"in({i+1}) = in({i+1}).setModelParameter('SignalLogging', 'off', 'SaveTime', 'off', 'SaveOutput', 'off', 'ReturnWorkspaceOutputs', 'off');", nargout=0)
        print(f"Model {i+1} configured: port {port}, IP 127.0.0.1")

    # Check that ArduPilot is ready for connection
    print("Checking ArduPilot readiness...")
    time.sleep(5)  # Give time for full ArduPilot startup
    
    # Check that ArduPilot processes are running
    try:
        result = subprocess.run(['wsl', 'pgrep', '-f', 'sim_vehicle'], capture_output=True, text=True)
        if result.returncode == 0:
            print("ArduPilot processes launched successfully")
        else:
            print("ERROR: ArduPilot processes not launched!")
            return
    except Exception as e:
        print(f"Error checking ArduPilot: {e}")
        return

    print("Launching parsim...")
    try:
        # Launch parsim without timeout (Timeout parameter not supported)
        print("Executing parsim...")
        eng.eval("out = parsim(in, 'ShowProgress', 'on', 'TransferBaseWorkspaceVariables', 'on');", nargout=0)
        print("parsim completed successfully")
    except Exception as e:
        print(f"Error in parsim: {e}")
        print("Attempting to stop...")
        try:
            eng.eval("parsim('stop');", nargout=0)
        except:
            pass
        # Initialize out as empty array on error
        try:
            eng.eval("out = [];", nargout=0)
        except:
            print("Failed to initialize out")

    # Output status
    try:
        for i, port in enumerate(ports):
            err = eng.eval(f"out({i+1}).ErrorMessage", nargout=1)
            if err == "":
                print(f"Experiment {i+1} (port {port}) completed successfully.")
            else:
                print(f"Experiment {i+1} (port {port}) completed with error: {err}")
    except Exception as e:
        print(f"Error checking status: {e}")
        print("Check ArduPilot terminals for diagnostics")

    print("All simulations completed.")

if __name__ == "__main__":
    main()
