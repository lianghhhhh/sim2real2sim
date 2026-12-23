#!/usr/bin/env python3
"""【主電腦】臨時的 HTTP/HTTPS proxy: 讓沒有外網的樹莓派 / 車「借」主電腦的網路 (只用標準函式庫)。

區網 (Wi-Fi 路由器) 沒接外網時, 樹莓派和車連不到網路; 主電腦另外用 Wi-Fi 連學校網路。
pis.sh 會在主電腦開這支 (只聽 127.0.0.1), 再用 `ssh -R` 把它接到樹莓派 / 車的 127.0.0.1 上,
那邊設 http_proxy / https_proxy 就能 apt / pip / git pull。ssh 斷掉就沒了, 樹莓派上什麼都不留。

    python3 net_proxy.py [--port 47880]       # 一般不用自己跑: pis.sh setup / pis.sh net-shell 會自動開

支援: CONNECT (https: pip, git, apt 的 https 來源) 與一般 http (apt 的 http 來源)。
"""
import argparse
import select
import socket
import socketserver
import sys
import threading
from urllib.parse import urlsplit

BUF = 65536
TIMEOUT = 60


def relay(a, b):
    """雙向轉送直到任一邊關掉。"""
    socks = [a, b]
    while True:
        r, _, x = select.select(socks, [], socks, TIMEOUT)
        if x or not r:
            return
        for s in r:
            try:
                data = s.recv(BUF)
            except OSError:
                return
            if not data:
                return
            (b if s is a else a).sendall(data)


def read_head(sock):
    """讀到 \\r\\n\\r\\n 為止; 回傳 (head bytes, 多讀到的 body)。"""
    buf = b''
    while b'\r\n\r\n' not in buf:
        chunk = sock.recv(BUF)
        if not chunk:
            return None, b''
        buf += chunk
        if len(buf) > 1 << 20:
            return None, b''
    head, rest = buf.split(b'\r\n\r\n', 1)
    return head, rest


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        c = self.request
        c.settimeout(TIMEOUT)
        try:
            head, rest = read_head(c)
            if not head:
                return
            lines = head.decode('latin-1').split('\r\n')
            method, target, version = lines[0].split(' ', 2)
            if method.upper() == 'CONNECT':
                host, _, port = target.rpartition(':')
                up = socket.create_connection((host.strip('[]'), int(port or 443)), timeout=TIMEOUT)
                c.sendall(b'HTTP/1.1 200 Connection established\r\n\r\n')
                if rest:
                    up.sendall(rest)
            else:
                u = urlsplit(target)
                if not u.hostname:
                    c.sendall(b'HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\n')
                    return
                path = (u.path or '/') + (('?' + u.query) if u.query else '')
                hdrs = [l for l in lines[1:] if l and l.split(':', 1)[0].strip().lower()
                        not in ('proxy-connection', 'connection', 'keep-alive', 'proxy-authorization')]
                hdrs.append('Connection: close')      # 一個連線一個請求, 最簡單也最不會錯
                up = socket.create_connection((u.hostname, u.port or 80), timeout=TIMEOUT)
                up.sendall(('%s %s %s\r\n' % (method, path, version) + '\r\n'.join(hdrs)
                            + '\r\n\r\n').encode('latin-1') + rest)
                # 回應的 header 也改成 Connection: close, 讓 client 知道這條連線用完就關
                rhead, rrest = read_head(up)
                if rhead is None:
                    return
                rl = rhead.decode('latin-1').split('\r\n')
                rl = [rl[0]] + [l for l in rl[1:] if l.split(':', 1)[0].strip().lower()
                                not in ('connection', 'keep-alive', 'proxy-connection')]
                rl.append('Connection: close')
                c.sendall(('\r\n'.join(rl) + '\r\n\r\n').encode('latin-1') + rrest)
            relay(c, up)
            up.close()
        except (OSError, ValueError) as e:
            try:
                c.sendall(b'HTTP/1.1 502 Bad Gateway\r\nConnection: close\r\n\r\n')
            except OSError:
                pass
            print('net_proxy: %s' % e, file=sys.stderr)


class Server(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=47880)
    ap.add_argument('--bind', default='127.0.0.1')
    a = ap.parse_args()
    srv = Server((a.bind, a.port), Handler)
    print('net_proxy: %s:%d' % (a.bind, srv.server_address[1]), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
