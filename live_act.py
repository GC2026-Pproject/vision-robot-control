"""SSH JSON protocol for the team GPU."""
import json
import signal
import sys

def message(stdout, *, peer="GPU worker"):
    for line in stdout:
        if line.startswith("OMX "):
            result = json.loads(line[4:])
            if "error" in result:
                raise RuntimeError(f"{peer}: {result['error']}")
            return result
        print(line.rstrip(), file=sys.stderr)
    hint = "check the SSH/Docker error above" if peer == "GPU worker" else "see the driver error above and docker logs --tail 80 omx-follower-remote-act"
    raise RuntimeError(f"{peer} disconnected; {hint}")

def predict(proc, obs, timeout=None, *, peer="GPU worker"):
    def expired(signum, frame):
        raise TimeoutError(f"{peer} request timed out; holding last target")

    if timeout:
        previous = signal.signal(signal.SIGALRM, expired)
        signal.setitimer(signal.ITIMER_REAL, timeout)
    try:
        proc.stdin.write(json.dumps(obs) + "\n")
        proc.stdin.flush()
        return message(proc.stdout, peer=peer)
    finally:
        if timeout:
            signal.setitimer(signal.ITIMER_REAL, 0)
            signal.signal(signal.SIGALRM, previous)
