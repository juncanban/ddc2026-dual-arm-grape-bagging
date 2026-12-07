"""板端 SFTP 只读下载工具（凭据不落盘）。

用法：
    RDK_PWD=<密码> python rdk_sftp.py <本地目录> <远端路径> [<远端路径> ...]
"""
import os
import sys
import posixpath
import paramiko

HOST = os.environ.get("RDK_HOST", "10.10.2.14")
PORT = int(os.environ.get("RDK_PORT", "22"))
USER = os.environ.get("RDK_USER", "root")
PASSWORD = os.environ["RDK_PWD"]


def main():
    local_dir = sys.argv[1]
    remotes = sys.argv[2:]
    os.makedirs(local_dir, exist_ok=True)
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, port=PORT, username=USER, password=PASSWORD,
              timeout=10, banner_timeout=15, auth_timeout=15,
              allow_agent=False, look_for_keys=False)
    sftp = c.open_sftp()
    for r in remotes:
        name = posixpath.basename(r.rstrip("/")) or "root"
        dst = os.path.join(local_dir, name)
        sftp.get(r, dst)
        print(f"OK {r} -> {dst} ({os.path.getsize(dst)} bytes)")
    sftp.close()
    c.close()


if __name__ == "__main__":
    main()
