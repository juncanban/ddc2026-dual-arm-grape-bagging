"""板端 SFTP 上传工具（凭据不落盘）。

用法：
    RDK_PWD=<密码> python rdk_put.py <本地文件> <远端路径> [<本地文件> <远端路径> ...]
"""
import os
import sys
import paramiko

HOST = os.environ.get("RDK_HOST", "10.10.2.14")
PORT = int(os.environ.get("RDK_PORT", "22"))
USER = os.environ.get("RDK_USER", "root")
PASSWORD = os.environ["RDK_PWD"]


def main():
    pairs = sys.argv[1:]
    if len(pairs) < 2 or len(pairs) % 2:
        print("usage: rdk_put.py <local> <remote> [<local> <remote> ...]")
        return 2
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, port=PORT, username=USER, password=PASSWORD,
              timeout=10, banner_timeout=15, auth_timeout=15,
              allow_agent=False, look_for_keys=False)
    sftp = c.open_sftp()
    for i in range(0, len(pairs), 2):
        local, remote = pairs[i], pairs[i + 1]
        sftp.put(local, remote)
        print(f"OK {local} -> {remote} ({os.path.getsize(local)} bytes)")
    sftp.close()
    c.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
