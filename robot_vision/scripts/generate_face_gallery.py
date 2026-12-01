#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""生成仿真人物头部贴图，以及与之相同的人脸相册。

Gazebo 贴图和相册使用同一张正面图，识别节点用 ORB 做匹配。
另外写两张亮度不同的副本，避免只登记一张图。
"""
import os
import struct
import zlib


ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
TEXTURE_DIR = os.path.join(ROOT, "robot_description", "media", "materials", "textures")
GALLERY_DIR = os.path.join(ROOT, "robot_vision", "data", "faces")
SIZE = 256


def write_png(path, rgb):
    width = height = SIZE
    raw = b"".join(b"\x00" + rgb[y * width * 3:(y + 1) * width * 3] for y in range(height))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")
    directory = os.path.dirname(path)
    if not os.path.isdir(directory):
        os.makedirs(directory)
    with open(path, "wb") as handle:
        handle.write(png)


def clamp(value):
    return 0 if value < 0 else 255 if value > 255 else int(value)


def blank(color):
    pixel = bytes((clamp(color[0]), clamp(color[1]), clamp(color[2])))
    return bytearray(pixel * (SIZE * SIZE))


def put(buf, x, y, color):
    if x < 0 or y < 0 or x >= SIZE or y >= SIZE:
        return
    index = (y * SIZE + x) * 3
    buf[index] = clamp(color[0])
    buf[index + 1] = clamp(color[1])
    buf[index + 2] = clamp(color[2])


def fill_ellipse(buf, cx, cy, rx, ry, color):
    for y in range(int(cy - ry), int(cy + ry) + 1):
        for x in range(int(cx - rx), int(cx + rx) + 1):
            dx = (x - cx) / float(rx)
            dy = (y - cy) / float(ry)
            if dx * dx + dy * dy <= 1.0:
                put(buf, x, y, color)


def fill_rect(buf, x0, y0, x1, y1, color):
    for y in range(int(y0), int(y1) + 1):
        for x in range(int(x0), int(x1) + 1):
            put(buf, x, y, color)


def shade(buf, gain):
    out = bytearray(len(buf))
    for index, value in enumerate(buf):
        out[index] = clamp(value * gain)
    return out


def flip_horizontal(buf):
    out = bytearray(len(buf))
    for y in range(SIZE):
        for x in range(SIZE):
            src = (y * SIZE + x) * 3
            dst = (y * SIZE + (SIZE - 1 - x)) * 3
            out[dst:dst + 3] = buf[src:src + 3]
    return out


def draw_liming():
    buf = blank((70, 110, 160))
    fill_ellipse(buf, 128, 78, 78, 36, (25, 25, 25))
    fill_ellipse(buf, 128, 132, 72, 86, (196, 164, 132))
    fill_rect(buf, 70, 196, 186, 255, (40, 70, 150))
    fill_ellipse(buf, 92, 124, 14, 9, (245, 245, 245))
    fill_ellipse(buf, 164, 124, 14, 9, (245, 245, 245))
    fill_ellipse(buf, 92, 124, 6, 6, (20, 20, 20))
    fill_ellipse(buf, 164, 124, 6, 6, (20, 20, 20))
    fill_rect(buf, 74, 104, 112, 110, (20, 20, 20))
    fill_rect(buf, 144, 104, 182, 110, (20, 20, 20))
    fill_ellipse(buf, 128, 158, 8, 16, (150, 110, 90))
    fill_ellipse(buf, 128, 188, 22, 8, (120, 50, 60))
    fill_ellipse(buf, 108, 166, 5, 5, (40, 30, 30))
    for index in range(6):
        fill_rect(buf, 18 + index * 10, 18, 24 + index * 10, 28, (255, 220, 40))
        fill_rect(buf, 200, 18 + index * 12, 214, 26 + index * 12, (255, 255, 255))
    return buf


def draw_wangfang():
    buf = blank((150, 90, 70))
    fill_ellipse(buf, 128, 150, 96, 110, (20, 20, 30))
    fill_ellipse(buf, 128, 136, 68, 80, (214, 186, 168))
    fill_rect(buf, 64, 200, 192, 255, (40, 40, 150))
    fill_rect(buf, 70, 112, 112, 128, (15, 15, 15))
    fill_rect(buf, 144, 112, 186, 128, (15, 15, 15))
    fill_rect(buf, 112, 118, 144, 124, (15, 15, 15))
    fill_ellipse(buf, 90, 128, 8, 6, (250, 250, 250))
    fill_ellipse(buf, 166, 128, 8, 6, (250, 250, 250))
    fill_ellipse(buf, 90, 128, 3, 3, (10, 10, 10))
    fill_ellipse(buf, 166, 128, 3, 3, (10, 10, 10))
    fill_ellipse(buf, 128, 160, 6, 12, (170, 130, 120))
    fill_ellipse(buf, 128, 190, 16, 6, (90, 40, 70))
    fill_ellipse(buf, 168, 96, 8, 8, (40, 40, 220))
    for index in range(5):
        fill_ellipse(buf, 28, 40 + index * 28, 8, 8, (255, 255, 255))
        fill_rect(buf, 214, 30 + index * 18, 236, 40 + index * 18, (30, 30, 30))
    return buf


def main():
    people = (
        ("liming", "李明", draw_liming()),
        ("wangfang", "王芳", draw_wangfang()),
    )
    for texture_name, person_name, image in people:
        write_png(os.path.join(TEXTURE_DIR, "face_%s.png" % texture_name), image)
        folder = os.path.join(GALLERY_DIR, person_name)
        write_png(os.path.join(folder, "front.png"), image)
        write_png(os.path.join(folder, "bright.png"), shade(image, 1.15))
        write_png(os.path.join(folder, "dark.png"), shade(image, 0.85))
        write_png(os.path.join(folder, "mirror.png"), flip_horizontal(image))
        print(folder)


if __name__ == "__main__":
    main()
