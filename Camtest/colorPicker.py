from PIL import Image
import numpy as np
from skimage.color import rgb2lab

IMG = "20260912165953.jpeg"

# Box covering ONLY goal pixels: (x, y, w, h). Check in an image viewer.
BOX = (200, 38, 30, 20)
PAD = 6   # margin added around the 10th..90th percentile range

img = np.array(Image.open(IMG).convert("RGB")) / 255.0
x, y, w, h = BOX
patch = img[y:y + h, x:x + w]
lab = rgb2lab(patch).reshape(-1, 3)

for name, ch in zip("Lab", lab.T):
    print("%s: min %6.1f  p10 %6.1f  median %6.1f  p90 %6.1f  max %6.1f" % (
        name, ch.min(), np.percentile(ch, 10), np.median(ch), np.percentile(ch, 90), ch.max()))

lo = np.percentile(lab, 10, axis=0) - PAD
hi = np.percentile(lab, 90, axis=0) + PAD
lo[0] = max(lo[0], 0)
hi[0] = min(hi[0], 100)
print("YELLOW_LAB = [%d, %d, %d, %d, %d, %d]" % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))