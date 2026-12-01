"""Generate and verify the Lab-02 AprilTag tag36h11 vector print kit."""
import argparse
from pathlib import Path

import cv2
import numpy as np
from reportlab.lib.pagesizes import A4
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.units import mm

from lab02_vision import detected, detector


def tag_bits(tag_id):
    tags = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    bitmap = cv2.aruco.generateImageMarker(tags, tag_id, 8)
    test = np.pad(np.repeat(np.repeat(bitmap, 16, axis=0), 16, axis=1), 20, constant_values=255)
    if set(detected(test, detector())) != {tag_id}:
        raise ValueError(f"failed bitmap validation for tag {tag_id}")
    return bitmap


def sheet(path):
    paper = Canvas(str(path), pagesize=A4, invariant=1)
    paper.setTitle("Lab-02 AprilTag tag36h11 print kit")
    def heading(title):
        paper.setFont("Helvetica-Bold", 14)
        paper.drawString(15*mm, 282*mm, title)
        paper.setFont("Helvetica", 9)
        paper.drawString(15*mm, 276*mm, "Print 100% / Actual size. Confirm black edge and 50 mm scale.")
        paper.line(15*mm, 267*mm, 65*mm, 267*mm)
        for x in (15, 65):
            paper.line(x*mm, 265*mm, x*mm, 269*mm)
        paper.drawString(68*mm, 266*mm, "50 mm")

    def draw(tag, size, cx, cy):
        cell = size*mm/8
        x, y = (cx-size/2)*mm, (cy-size/2)*mm
        for (row, column), color in np.ndenumerate(tag_bits(tag)):
            if color == 0:
                paper.rect(x+column*cell, y+(7-row)*cell, cell, cell, fill=1, stroke=0)
        paper.setFont("Helvetica", 8)
        paper.drawCentredString(cx*mm, y-cell-4*mm, f"ID {tag} / {size} mm black edge")

    heading("Body and thigh tags (choose one size per ID)")
    for x, size in zip((42, 105, 168), (40, 50, 60)):
        draw(0, size, x, 222)
    for row, tag in enumerate(range(5, 11)):
        for x, size in zip((44, 105, 166), (12, 15, 16)):
            draw(tag, size, x, 159-row*26)
    paper.showPage()
    for pair in ((1, 2), (3, 4)):
        heading("Ground tags")
        for tag, y in zip(pair, (200, 79)):
            draw(tag, 80, 105, y)
        paper.showPage()
    paper.save()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    sheet(parser.parse_args().output)
