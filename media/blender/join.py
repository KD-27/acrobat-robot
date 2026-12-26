"""Makes the video, or a sheet of small pictures, out of the rendered pictures.

    python media/blender/join.py PICTURES OUT.mp4
    python media/blender/join.py PICTURES OUT.jpg
"""
import glob
import os
import sys
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np

import finish
import words

folder, out = sys.argv[1:3]
files = sorted(glob.glob(os.path.join(folder, "*.png")))
one = lambda f: words.write(finish.polish(cv2.imread(f), int(os.path.basename(f)[:-4])), int(os.path.basename(f)[:-4]))
if out.endswith(".jpg"):
    small = []
    for f in files:
        p = cv2.resize(one(f), (384, 216), interpolation=cv2.INTER_AREA)
        cv2.putText(p, os.path.basename(f)[:-4], (6, 208), 0, .45, (255, 255, 255), 1, cv2.LINE_AA)
        small.append(p)
    small += [np.zeros_like(small[0])] * (-len(small) % 6)
    rows = [np.hstack(small[i:i + 6]) for i in range(0, len(small), 6)]
    for i in range(0, len(rows), 9):
        cv2.imwrite(out.replace(".jpg", f"{i // 9 + 1}.jpg"), np.vstack(rows[i:i + 9]))
    print(len(files), "pictures")
else:
    import imageio.v2 as imageio
    w = imageio.get_writer(out, fps=30, quality=None, macro_block_size=8, ffmpeg_params=["-crf", "18", "-preset", "slow", "-pix_fmt", "yuv420p", "-threads", "2"])
    with ThreadPoolExecutor(2) as pool:
        for i in range(0, len(files), 16):
            for p in pool.map(one, files[i:i + 16]):
                w.append_data(p[:, :, ::-1])
    w.close()
    print(f"{len(files) / 30:.1f} seconds of film")
