"""Exercise the real probe executable against a local MSP test double."""
import functools
import operator
import socket
import subprocess
import sys


def check(mode, expected):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        listener.settimeout(3)
        port = listener.getsockname()[1]
        with subprocess.Popen([sys.argv[1], str(port)], stdout=subprocess.PIPE,
                              text=True) as process:
            client, _ = listener.accept()
            with client, client.makefile("rb") as incoming:
                client.settimeout(3)
                for cmd, data in enumerate((b"\x00\x01\x31", b"BTFL", b"\x04\x05\x01"), 1):
                    request = incoming.read(6)
                    if request != b"$M<" + bytes([0, cmd, cmd]):
                        raise RuntimeError(f"Unexpected request {request!r}")
                    if mode == "timeout":
                        break
                    if mode == "other" and cmd == 2:
                        data = b"TEST"
                    payload = bytes([len(data), cmd]) + data
                    checksum = functools.reduce(operator.xor, payload)
                    client.sendall(b"$M>")
                    client.sendall(payload + bytes([checksum ^ (mode == "corrupt")]))
                    if mode == "corrupt" or (mode == "other" and cmd == 2):
                        break
                output, _ = process.communicate(timeout=4)
                if process.returncode != (0 if mode == "valid" else 1) or expected not in output:
                    raise RuntimeError(f"{mode}: {output!r}")
                print(mode, output.strip())


check("valid", "BTFL 4.5.1   API 1.49")
check("corrupt", "checksum")
check("other", "not Betaflight")
check("timeout", "timeout")
