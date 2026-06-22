#!/usr/bin/env python3
"""
photo_receiver.py — 接收 Final_Car_Photo 传回的照片

用法:
    python3 photo_receiver.py [--port 8087] [--dir ./photos/]

流程:
    1. 监听 TCP 端口
    2. 收到 "PHOTO <size>" 头 → 读取 size 字节 JPEG
    3. 保存为 photos/photo_0001.jpg, photo_0002.jpg, ...
    4. 继续等下一张
"""

import socket
import os
import argparse
from datetime import datetime


def recv_exact(sock, n):
    """精确接收 n 字节"""
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("连接断开")
        buf += chunk
    return buf


def recv_line(sock):
    """接收一行，正确处理 \\r\\n"""
    buf = b""
    while True:
        ch = sock.recv(1)
        if not ch:
            raise ConnectionError("连接断开")
        if ch == b"\r":
            # 吃掉紧随的 \n
            orig = sock.gettimeout()
            sock.settimeout(0.05)
            try:
                nxt = sock.recv(1)
                if nxt and nxt != b"\n":
                    buf += nxt
            except:
                pass
            sock.settimeout(orig)
            if buf:
                break
            continue
        if ch == b"\n":
            if buf:
                break
            continue
        buf += ch
    return buf.decode("ascii", errors="replace").strip()


def main():
    parser = argparse.ArgumentParser(description="Final_Car Photo Receiver")
    parser.add_argument("--port", type=int, default=8087, help="监听端口")
    parser.add_argument("--dir", default="./photos/", help="照片保存目录")
    parser.add_argument("--timeout", type=int, default=60, help="连接超时(秒)")
    args = parser.parse_args()

    os.makedirs(args.dir, exist_ok=True)

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", args.port))
    server.listen(1)
    server.settimeout(args.timeout)

    print(f"📷 等待车连接... (端口 {args.port}, 保存到 {args.dir}/)")

    try:
        client, addr = server.accept()
        print(f"✅ 车已连接: {addr[0]}:{addr[1]}")
        client.settimeout(args.timeout)

        photo_num = 0
        while True:
            try:
                line = recv_line(client)
            except ConnectionError:
                print("⚠️  连接断开, 重新等待...")
                client.close()
                server.settimeout(args.timeout)
                client, addr = server.accept()
                print(f"✅ 车已重新连接: {addr[0]}")
                client.settimeout(args.timeout)
                continue

            if not line.startswith("PHOTO "):
                continue

            parts = line.split()
            if len(parts) < 2:
                continue

            try:
                size = int(parts[1])
            except ValueError:
                continue

            print(f"📸 接收照片 {size:,} bytes...", end=" ", flush=True)

            try:
                jpeg_data = recv_exact(client, size)
            except ConnectionError as e:
                print(f"❌ {e}")
                continue

            photo_num += 1
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            fname = os.path.join(args.dir, f"photo_{photo_num:04d}_{ts}.jpg")
            with open(fname, "wb") as f:
                f.write(jpeg_data)

            print(f"✅ {fname} ({len(jpeg_data):,} bytes)")

    except socket.timeout:
        print(f"⏰ {args.timeout}秒内未连接, 退出")
    except KeyboardInterrupt:
        print("\n👋 退出")
    finally:
        server.close()


if __name__ == "__main__":
    main()
