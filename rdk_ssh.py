"""板端 SSH 只读命令工具（凭据不落盘）。

用法：
    RDK_PWD=<密码> python rdk_ssh.py "uname -a"
    RDK_HOST=10.10.2.14 RDK_PWD=<密码> python rdk_ssh.py "ip -br link show type can"
"""
import os
import sys
import paramiko

HOST = os.environ.get("RDK_HOST", "10.10.2.14")
PORT = int(os.environ.get("RDK_PORT", "22"))
USER = os.environ.get("RDK_USER", "root")
PASSWORD = os.environ["RDK_PWD"]

def main():
    cmd = " ".join(sys.argv[1:]) or "uname -a"
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, port=PORT, username=USER, password=PASSWORD,
              timeout=10, banner_timeout=15, auth_timeout=15,
              allow_agent=False, look_for_keys=False)
    stdin, stdout, stderr = c.exec_command(cmd, timeout=120)
    out = stdout.read().decode("utf-8", "replace")
    err = stderr.read().decode("utf-8", "replace")
    code = stdout.channel.recv_exit_status()
    if out:
        sys.stdout.write(out)
    if err:
        sys.stderr.write(err)
    sys.stderr.write(f"\n[exit={code}]\n")
    c.close()

if __name__ == "__main__":
    main()
