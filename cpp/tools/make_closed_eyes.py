"""Make tests/data/astronaut_closed.png: paint skin over both eyes of astronaut_640.png.

Usage (Python with mediapipe): python make_closed_eyes.py <in.png> <face_landmarker.task> <out.png>
"""
import sys, numpy as np, cv2, mediapipe as mp
from mediapipe.tasks.python import vision, BaseOptions
img = cv2.imread(sys.argv[1])
lm = vision.FaceLandmarker.create_from_options(vision.FaceLandmarkerOptions(
    base_options=BaseOptions(model_asset_path=sys.argv[2]), running_mode=vision.RunningMode.IMAGE))
L=[362,385,387,263,373,380]; R=[33,160,158,133,153,144]
# full eye contours (upper+lower lids)
LC=[263,249,390,373,374,380,381,382,362,398,384,385,386,387,388,466]
RC=[33,7,163,144,145,153,154,155,133,173,157,158,159,160,161,246]
def run(im):
    r = lm.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(im, cv2.COLOR_BGR2RGB)))
    if not r.face_landmarks: return None, None
    p = np.array([[q.x*im.shape[1], q.y*im.shape[0]] for q in r.face_landmarks[0]])
    def ear(i): a=p[i]; return (np.linalg.norm(a[1]-a[5])+np.linalg.norm(a[2]-a[4]))/(2*np.linalg.norm(a[0]-a[3]))
    return p, (ear(L), ear(R))
p, e = run(img); print("open EAR", e)
out = img.copy()
for C in (LC, RC):
    poly = p[C].astype(np.int32)
    x,y,w,h = cv2.boundingRect(poly)
    pad = int(h*1.2)+4
    skin = img[y+h+pad: y+h+2*pad, x: x+w].reshape(-1,3).mean(0)
    hull = cv2.convexHull(poly)
    big = cv2.dilate(np.zeros(img.shape[:2],np.uint8), None)
    mask = np.zeros(img.shape[:2], np.uint8); cv2.fillPoly(mask, [hull], 255)
    mask = cv2.dilate(mask, np.ones((7,7),np.uint8))
    out[mask>0] = skin
    # lash line along the lower lid
    cy = int(poly[:,1].mean()+h*0.2)
    cv2.ellipse(out, (x+w//2, cy), (w//2, max(2,h//4)), 0, 0, 180, (30,25,25), 2)
out = cv2.GaussianBlur(out,(3,3),0)*0+out
cv2.imwrite(sys.argv[3], out)
print("closed EAR", run(out)[1])
