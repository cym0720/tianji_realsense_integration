"""Generate and verify an A4 target, or detect corners in a raw colour image."""
import argparse
from dataclasses import dataclass
from math import isfinite
from pathlib import Path
import re

import cv2 as cv
import numpy as np
import yaml

DEFAULT = Path(__file__).resolve().parents[1] / 'configs/cameras/charuco.yaml'
PT = 72 / 25.4


@dataclass(frozen=True)
class Target:
    columns: int
    rows: int
    square_mm: float
    marker_mm: float
    dictionary: str
    border_bits: int
    min_corners: int

    @classmethod
    def load(cls, path):
        try:
            obj = cls(**yaml.safe_load(Path(path).read_text(encoding='utf-8')))
        except TypeError as e:
            raise ValueError('Missing or unknown ChArUco setting') from e
        for n in (obj.columns, obj.rows, obj.border_bits, obj.min_corners):
            if type(n) is not int or n < 1:
                raise ValueError('Grid, border and corner counts must be positive integers')
        for n in (obj.square_mm, obj.marker_mm):
            if type(n) not in (float, int) or not isfinite(n) or n <= 0:
                raise ValueError('Lengths must be finite positive millimetres')
        if (min(obj.columns, obj.rows) < 3 or obj.border_bits > 4 or
                not 6 <= obj.min_corners <= (obj.columns - 1) * (obj.rows - 1)):
            raise ValueError('Invalid grid, marker border or minimum corner count')
        if obj.marker_mm >= obj.square_mm or min(obj.origin) < 20 or obj.origin[0] < 28:
            raise ValueError('Check marker size and A4 printable area including rulers')
        if not isinstance(obj.dictionary, str) or not re.fullmatch(r'DICT_([4-7])X\1_(50|100|250|1000)', obj.dictionary):
            raise ValueError('Expected a predefined ArUco dictionary, e.g. DICT_4X4_50')
        if obj.columns * obj.rows // 2 > len(obj.codes().bytesList):
            raise ValueError('Too few unique marker IDs in dictionary')
        return obj

    @property
    def origin(self):
        return ((297 - self.columns * self.square_mm) / 2, (210 - self.rows * self.square_mm) / 2)

    def codes(self):
        return cv.aruco.getPredefinedDictionary(getattr(cv.aruco, self.dictionary))

    def board(self):
        board = cv.aruco.CharucoBoard((self.columns, self.rows), self.square_mm / 1000,
                                      self.marker_mm / 1000, self.codes())
        board.setLegacyPattern(False)
        return board


def make(cfg, path):
    import pymupdf as pdf
    codes, board = cfg.codes(), cfg.board()
    x0, y0 = cfg.origin
    with pdf.open() as doc:
        page = doc.new_page(width=297 * PT, height=210 * PT)
        shape = page.new_shape()

        def square(x, y, w):
            shape.draw_rect(pdf.Rect(x * PT, y * PT, (x + w) * PT, (y + w) * PT))

        for y in range(cfg.rows):
            for x in range(cfg.columns):
                if (x + y) % 2 == 0:
                    square(x0 + x * cfg.square_mm, y0 + y * cfg.square_mm, cfg.square_mm)
        cells = codes.markerSize + 2 * cfg.border_bits
        side = cfg.marker_mm / cells
        for mid, points in zip(board.getIds(), board.getObjPoints()):
            left, top = points[0, :2].astype(float) * 1000
            bits = cv.aruco.generateImageMarker(codes, int(mid), cells, borderBits=cfg.border_bits)
            for r, c in zip(*np.where(bits == 0)):
                square(x0 + left + c * side, y0 + top + r * side, side)
        shape.finish(color=None, fill=(0, 0, 0))
        shape.commit()

        def text(x, y, s, sz=10, font='helv', angle=0):
            page.insert_text((x * PT, y * PT), s, fontsize=sz, fontname=font, rotate=angle)

        def line(x, y, u, v):
            page.draw_line((x * PT, y * PT), (u * PT, v * PT), width=.17 * PT)

        text(29.5, 12, 'TJ-C1    /    ChArUco', 12, 'hebo')
        text(87, 12, f'{cfg.columns} x {cfg.rows}   |   {cfg.square_mm:g} / {cfg.marker_mm:g} mm   |   '
             f'{cfg.dictionary}   |   border {cfg.border_bits}   |   ID 0 - {len(board.getIds()) - 1}', 9)
        text(226, 12, 'A4    /    100%', 11, 'hebo')
        text(29.5, 201, '按实际大小打印，不缩放。横、竖标尺各为 100 mm。', 11, 'china-s')
        text(143, 201, 'X   100 mm')
        text(14, 115, 'Y   100 mm', 10, 'helv', 90)
        line(167.5, 200, 267.5, 200)
        line(18, 55, 18, 155)
        for i in range(11):
            t = 1.6 if i % 5 == 0 else .85
            line(167.5 + i * 10, 200 - t, 167.5 + i * 10, 200 + t)
            line(18 - t, 55 + i * 10, 18 + t, 55 + i * 10)
        doc.save(str(path), deflate=True, garbage=4)


def detect(cfg, image, strict=False):
    if image is None:
        raise ValueError('Cannot read image')
    board = cfg.board()
    params = cv.aruco.DetectorParameters()
    params.markerBorderBits = cfg.border_bits
    detector = cv.aruco.CharucoDetector(board, cv.aruco.CharucoParameters(), params)
    pts, ids, markers, mids = detector.detectBoard(image)
    if ids is None or len(ids) < cfg.min_corners or board.checkCharucoCornersCollinear(ids):
        raise ValueError('Insufficient independent corners')
    print('markers', len(mids), 'corners', len(ids))
    if strict:
        if (sorted(mids.ravel()) != list(board.getIds()) or
                sorted(ids.ravel()) != list(range(len(board.getChessboardCorners())))):
            raise ValueError('PDF IDs do not match the configured board')
        origin = np.asarray(cfg.origin) * 10
        for mid, corners in zip(mids.ravel(), markers):
            target = origin + board.getObjPoints()[mid][:, :2] * 10000
            if np.max(np.abs(corners.reshape(-1, 2) + .5 - target)) > 2:
                raise ValueError('Printed marker dimensions do not match configuration')
    return board.getChessboardCorners()[ids.ravel()], pts.reshape(-1, 2)


def check(cfg, path):
    import pymupdf as pdf
    with pdf.open(str(path)) as doc:
        page = doc[0]
        if len(doc) != 1 or not np.allclose([page.rect.width / PT, page.rect.height / PT], [297, 210], atol=.001):
            raise ValueError('Expected one landscape A4 page')
        pix = page.get_pixmap(matrix=pdf.Matrix(10 / PT, 10 / PT), colorspace=pdf.csGRAY)
        im = np.frombuffer(pix.samples, np.uint8).reshape(pix.height, pix.width)
        xyz, uv = detect(cfg, im, strict=True)
        err = np.linalg.norm(uv + .5 - (np.asarray(cfg.origin) * 10 + xyz[:, :2] * 10000), axis=1)
        if err.max() > 2:
            raise ValueError('PDF corner geometry does not match configuration')
        return im


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['make', 'check', 'photo'])
    parser.add_argument('file', type=Path)
    parser.add_argument('--config', type=Path, default=DEFAULT)
    args = parser.parse_args()
    cfg = Target.load(args.config)
    if args.mode == 'photo':
        detect(cfg, cv.imread(str(args.file), cv.IMREAD_GRAYSCALE))
        return
    if args.mode == 'make':
        if args.file.exists() or args.file.suffix.lower() != '.pdf':
            parser.error('Choose a new .pdf file')
        make(cfg, args.file)
    check(cfg, args.file)


if __name__ == '__main__':
    main()
