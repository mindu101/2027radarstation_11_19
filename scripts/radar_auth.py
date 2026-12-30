#!/usr/bin/python3 -I
"""ET3 login-keyring entry and sudo askpass for the local radar network step."""
import getpass
import os
from pathlib import Path
import stat
import sys

try:
    import gi
    gi.require_version('Secret', '1')
    from gi.repository import GLib, Secret
except (ImportError, ValueError):
    sys.exit('系统密钥环不可用，请安装 python3-gi 和 gir1.2-secret-1 或使用终端授权。')

SCHEMA = Secret.Schema.new('org.et3.Radar.Network', Secret.SchemaFlags.NONE,
                           {'purpose': Secret.SchemaAttributeType.STRING})
ATTRS = {'purpose': 'radar-network'}
LABEL = 'ET3 雷达站 · 雷达网络授权'


def main():
    args = sys.argv[1:]
    if args == ['--available']:
        # Check for an entry without fetching its value or unlocking the collection.
        service = Secret.Service.get_sync(Secret.ServiceFlags.NONE, None)
        matches = service.search_sync(SCHEMA, ATTRS, Secret.SearchFlags.NONE, None)
        return 0 if matches else 1
    if args == ['--save']:
        if not sys.stdin.isatty():
            sys.exit('请在终端中输入密码。')
        password = getpass.getpass('请输入用于雷达网络配置的系统密码（不显示）：')
        if not password:
            sys.exit('未保存空密码。')
        if not Secret.password_store_sync(SCHEMA, ATTRS, Secret.COLLECTION_DEFAULT,
                                          LABEL, password, None):
            sys.exit('系统密钥环保存失败。')
        print('已保存到当前用户的登录密钥环。')
        return 0
    if args == ['--forget']:
        Secret.password_clear_sync(SCHEMA, ATTRS, None)
        print('已清除 ET3 的雷达网络授权。')
        return 0

    # Refuse ordinary execution so a manual invocation cannot print the password.
    if (len(args) != 1 or not stat.S_ISFIFO(os.fstat(1).st_mode)
            or Path(f'/proc/{os.getppid()}/comm').read_text().strip() != 'sudo'):
        return 1
    password = Secret.password_lookup_sync(SCHEMA, ATTRS, None)
    if not password:
        return 1
    sys.stdout.write(password + '\n')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, GLib.Error):
        sys.exit('无法访问雷达网络授权，请检查当前用户的登录密钥环。')
