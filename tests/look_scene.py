"""Generated pictures of what the camera sees during a look (version 2):
the mold plate with its round opening somewhere on it, behind the fixed
camera side (brush, holder, hose). No camera picture is used or stored:
everything is drawn from numbers, so the tests can put the mold anywhere and
know exactly where it is.

What is drawn follows what the recorded pictures of this machine show: the
camera looks into the opening at an angle, so the sample appears through the
opening a little to one side and the far wall of the opening shows as a
crescent. The rim (the full circle round sample and wall) is what the look
has to find.

These pictures are simple. A result on them says that the geometry, the
signs and the refusals of the look are right; it does not say how well the
look does on a real mold that was moved far. Only the machine can show that.
"""
import functools
import json
import math

import numpy as np
import cv2


@functools.lru_cache(maxsize=24)
def _texture(seed, k, H, W, sigma, amp):
    """A soft random pattern (the same one for the same seed and number k)."""
    rng = np.random.default_rng([int(seed), int(k)])
    t = cv2.GaussianBlur(rng.normal(0, 1, (H, W)).astype(np.float32), (0, 0), sigma)
    t = t / (float(t.std()) + 1e-9) * amp
    t.setflags(write=False)
    return t


def draw_tip(crop, cfg, tip_shift=(0.0, 0.0)):
    """The nozzle tip as the generated pictures show it: a light wedge with
    a dark edge, riding with the camera (drawn into the crop, in place, to
    a sixteenth of a pixel)."""
    ty0, ty1, tx0, tx1 = cfg["tip_rect"]
    sx, sy = tip_shift
    pts = np.array([[tx1 + sx, ty0 + 8 + sy], [tx1 + sx, ty1 - 8 + sy], [tx0 + 6 + sx, (ty0 + ty1) / 2 + 6 + sy],
                    [tx0 + 6 + sx, (ty0 + ty1) / 2 - 6 + sy]], np.float64)
    fixed = np.round(pts * 16.0).astype(np.int32)
    cv2.fillConvexPoly(crop, fixed, (205.0, 205.0, 210.0), lineType=cv2.LINE_AA, shift=4)
    cv2.polylines(crop, [fixed], True, (40.0, 40.0, 40.0), 2, lineType=cv2.LINE_AA, shift=4)
    return crop


@functools.lru_cache(maxsize=8)
def _camera_side(seed, H, W, polygons_json, tip_shift):
    """The fixed camera side: where it is (soft mask), how the plate darkens
    next to it, and what it looks like."""
    part = np.zeros((H, W), np.uint8)
    polys = [(np.array(p, float) + np.array(tip_shift, float)).round().astype(np.int32) for p in json.loads(polygons_json)]
    for q in polys:
        cv2.fillPoly(part, [q], 1)
    near = cv2.GaussianBlur(part.astype(np.float32), (0, 0), 14)
    body = np.empty((H, W, 3), np.float32)
    body[:] = (46.0, 48.0, 50.0)
    body += _texture(seed, 3, H, W, 5, 9.0)[..., None]
    body[..., 1] += 26.0 * (_texture(seed, 4, H, W, 40, 1.0) > 0)      # the green holder
    for q in polys:                              # seams and highlights on the parts
        cv2.polylines(body, [q], True, (150.0, 150.0, 150.0), 2, lineType=cv2.LINE_AA)
    m = cv2.GaussianBlur(part.astype(np.float32), (0, 0), 0.8)[..., None]
    return m, near, body


def look_scene(cfg, opening_px=None, seed=1, plate=(118, 120, 116), sample=(170, 172, 168), wall=(74, 76, 74),
               bed=(58, 60, 64), opening_mm=12.25, parallax_px=(-13.0, 0.0), rotate_deg=0.0, plate_mm=None,
               plate_centre_mm=(0.0, 0.0), extras=(), ink=None, bright=1.0, tilt=0.0, shadow=0.2, edge_px=1.1,
               true_map=False, tip_shift=(0.0, 0.0), camera_part=True, needle=(0.0, 0.0)):
    """One whole picture (float32 BGR, before camera noise).

    opening_px      -- where the middle of the opening's rim is in the picture (x, y), or None: no mold in
                       view (the head is at machine home; only the bed is seen)
    plate, sample, wall, bed -- colours (B, G, R) of the mold plate, of the sample seen through the opening, of
                       the wall of the opening, and of what lies round the plate
    opening_mm      -- size of the opening
    parallax_px     -- how far the sample appears from the middle of the rim
    rotate_deg      -- the plate turned about the opening
    plate_mm        -- (width, height) of the plate, or None for a plate that fills the picture;
                       plate_centre_mm: where its middle is, seen from the opening
    extras          -- other round things on the plate: (x_mm, y_mm, across_mm, colour) seen from the opening;
                       colour None = another opening just like the mold's
    ink             -- None or (strength in %, (b, g, r) which channels it darkens, width in px): sprayed sample
    bright, tilt    -- exposure (1 = normal) and a left-to-right change of it
    shadow          -- how much darker the plate is next to the camera side (0 to 1)
    true_map        -- True: the opening is a circle on the plate, drawn through the camera map (a slight
                       ellipse in the picture); False: a circle in the picture
    tip_shift       -- the brush put back differently: the whole camera side moved by this many pixels
    needle          -- the trigger is closed and the needle stands forward: the nozzle tip alone is seen this
                       many pixels from where the pictures of a pass show it (on the machine about -0.4, +2.1)"""
    W, H = cfg["frame_size"]
    A = np.array(cfg["map_px_per_mm"], float)
    Ai = np.linalg.inv(A)
    scale = math.sqrt(abs(np.linalg.det(A)))
    tip_shift = (float(tip_shift[0]), float(tip_shift[1]))

    def soft(d):                      # 1 inside (d > 0), 0 outside, over about edge_px pixels
        return np.clip(d / edge_px + 0.5, 0.0, 1.0)[..., None]

    if opening_px is None:
        img = np.empty((H, W, 3), np.float32)
        img[:] = np.array(bed, np.float32)
        img += _texture(seed, 0, H, W, 14, 4.0)[..., None]
    else:
        ox, oy = float(opening_px[0]), float(opening_px[1])
        c, s = math.cos(math.radians(rotate_deg)), math.sin(math.radians(rotate_deg))
        tex = _texture(seed, 1, H, W, 9, 3.0)
        img = np.empty((H, W, 3), np.float32)
        img[:] = np.array(plate, np.float32)
        img += tex[..., None]

        def plate_axes(x0, y0, x1, y1):
            """Plate coordinates (mm, the plate's own axes, seen from the opening) of the pixels of a
            window: a plate point u (machine axes) is seen at opening - A u."""
            yy, xx = np.mgrid[y0:y1, x0:x1].astype(np.float32)
            ux = -(Ai[0, 0] * (xx - ox) + Ai[0, 1] * (yy - oy))
            uy = -(Ai[1, 0] * (xx - ox) + Ai[1, 1] * (yy - oy))
            return xx, yy, (c * ux + s * uy).astype(np.float32), (-s * ux + c * uy).astype(np.float32)

        if plate_mm is not None:
            xx, yy, px, py = plate_axes(0, 0, W, H)
            dx = plate_mm[0] / 2.0 - np.abs(px - plate_centre_mm[0])
            dy = plate_mm[1] / 2.0 - np.abs(py - plate_centre_mm[1])
            on = soft(np.minimum(dx, dy) * scale)
            ground = np.empty((H, W, 3), np.float32)
            ground[:] = np.array(bed, np.float32)
            ground += _texture(seed, 0, H, W, 14, 4.0)[..., None]
            img = ground * (1 - on) + img * on

        def hole(cx_mm, cy_mm, across_mm, colour):
            """A round thing on the plate at (cx, cy) mm in the plate's own axes."""
            mx, my = c * cx_mm - s * cy_mm, s * cx_mm + c * cy_mm       # back to machine axes
            qx, qy = ox - (A[0, 0] * mx + A[0, 1] * my), oy - (A[1, 0] * mx + A[1, 1] * my)    # its middle in the picture
            reach = across_mm / 2.0 * scale * 1.1 + abs(parallax_px[0]) + abs(parallax_px[1]) + 6
            x0, x1 = max(0, int(qx - reach)), min(W, int(qx + reach) + 1)
            y0, y1 = max(0, int(qy - reach)), min(H, int(qy + reach) + 1)
            if x1 <= x0 or y1 <= y0:
                return
            xx, yy, px, py = plate_axes(x0, y0, x1, y1)
            win = img[y0:y1, x0:x1]
            if true_map:
                d = ((across_mm / 2.0 - np.hypot(px - cx_mm, py - cy_mm)) * scale).astype(np.float32)
            else:
                d = (across_mm / 2.0 * scale - np.hypot(xx - qx, yy - qy)).astype(np.float32)
            there = 1.0
            if plate_mm is not None:
                there = soft(np.minimum(plate_mm[0] / 2.0 - np.abs(px - plate_centre_mm[0]),
                                        plate_mm[1] / 2.0 - np.abs(py - plate_centre_mm[1])) * scale)
            inside = soft(d) * there
            t = tex[y0:y1, x0:x1][..., None]
            if colour is not None:
                win[:] = win * (1 - inside) + np.array(colour, np.float32) * inside
                return
            # an opening like the mold's: the wall, and the sample seen through it a little to one side
            win[:] = win * (1 - inside) + (np.array(wall, np.float32) + 0.5 * t) * inside
            move = np.float32([[1, 0, parallax_px[0]], [0, 1, parallax_px[1]]])
            d2 = cv2.warpAffine(d, move, (x1 - x0, y1 - y0), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                                borderValue=-1e3)
            seen = soft(np.minimum(d, d2)) * there
            surface = np.empty(win.shape, np.float32)
            surface[:] = np.array(sample, np.float32)
            surface += 0.6 * t
            if ink is not None:
                strength, channels, wide = ink
                blob = np.exp(-0.5 * (((xx - qx - parallax_px[0]) ** 2 + (yy - qy - parallax_px[1]) ** 2) / wide ** 2))
                for k in range(3):
                    if channels[k]:
                        surface[..., k] *= 1.0 - strength / 100.0 * blob
            win[:] = win * (1 - seen) + surface * seen

        for ex, ey, across, colour in extras:
            hole(ex, ey, across if colour is not None else opening_mm, colour)
        hole(0.0, 0.0, opening_mm, None)
    # light: exposure, and a change of it across the picture
    if tilt:
        img *= (bright * (1.0 + tilt * (np.arange(W, dtype=np.float32) - W / 2.0) / W))[None, :, None]
    elif bright != 1.0:
        img *= bright
    if camera_part:
        m, near, body = _camera_side(seed, H, W, json.dumps(cfg["camera_part"]), tip_shift)
        if shadow > 0:      # the plate is darker next to the camera side
            img *= (1.0 - shadow * near)[..., None]
        img = img * (1 - m) + body * m
        # the nozzle tip stands in front of the plate, as in the pictures of a pass
        x0, y0, x1, y1 = cfg["crop"]
        ty0, ty1, tx0, tx1 = cfg["tip_rect"]
        a, b, c2, d = (int(round(y0 + ty0 + tip_shift[1])) - 4, int(round(y0 + ty1 + tip_shift[1])) + 4,
                       int(round(x0 + tx0 + tip_shift[0])) - 4, int(round(x0 + tx1 + tip_shift[0])) + 4)
        patch = np.empty((b - a, d - c2, 3), np.float32)
        patch[:] = np.array(plate, np.float32) * bright
        patch += _texture(seed, 1, H, W, 9, 3.0)[a:b, c2:d][..., None]
        img[a:b, c2:d] = patch
        crop = np.ascontiguousarray(img[y0:y1, x0:x1])
        draw_tip(crop, cfg, (tip_shift[0] + float(needle[0]), tip_shift[1] + float(needle[1])))
        img[y0:y1, x0:x1] = crop
    return img


def shoot(img, rng, noise=1.3, jpeg=92):
    """The picture as the recorder would store it: camera noise, 8 bits, JPEG."""
    out = np.clip(img + rng.normal(0, noise, img.shape).astype(np.float32), 0, 255).astype(np.uint8)
    if jpeg:
        ok, buf = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, int(jpeg)])
        out = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    return out


def opening_pixel(cfg, head, mold, tip_shift=(0.0, 0.0), spot=None):
    """Where the middle of the opening's rim is in the picture when the head
    stands at `head` and the mold middle is at `mold` (both mm from machine
    home): a plate point P is seen at landing place - A (P - head)."""
    A = np.array(cfg["map_px_per_mm"], float)
    x0, y0 = cfg["crop"][:2]
    at = np.array(spot if spot is not None else cfg["spot_px"], float) + np.array(tip_shift, float) + (x0, y0)
    p = at - A @ (np.array(mold, float) - np.array(cfg["aim_offset_mm"], float) - np.array(head, float))
    return float(p[0]), float(p[1])
