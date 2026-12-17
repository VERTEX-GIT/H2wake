"""Make squinting-eye variants of astronaut_640.png (eye opening scaled)."""
import sys, numpy as np, cv2, mediapipe as mp
from mediapipe.tasks.python import vision, BaseOptions
img = cv2.imread(sys.argv[1]); model = sys.argv[2]
lm = vision.FaceLandmarker.create_from_options(vision.FaceLandmarkerOptions(
    base_options=BaseOptions(model_asset_path=model), running_mode=vision.RunningMode.IMAGE))
L=[362,385,387,263,373,380]; R=[33,160,158,133,153,144]
LC=[263,249,390,373,374,380,381,382,362,398,384,385,386,387,388,466]
RC=[33,7,163,144,145,153,154,155,133,173,157,158,159,160,161,246]
def run(im):
    r = lm.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(im, cv2.COLOR_BGR2RGB)))
    p = np.array([[q.x*im.shape[1], q.y*im.shape[0]] for q in r.face_landmarks[0]])
    e = lambda i: (np.linalg.norm(p[i][1]-p[i][5])+np.linalg.norm(p[i][2]-p[i][4]))/(2*np.linalg.norm(p[i][0]-p[i][3]))
    return p, (round(e(L),3), round(e(R),3))
p,_ = run(img)
for scale, name in [(float(a.split(':')[0]), a.split(':')[1]) for a in sys.argv[3:]]:
    out = img.copy()
    for C in (LC, RC):
        poly = p[C]; x0,y0 = poly.min(0)-3; x1,y1 = poly.max(0)+3
        x0,y0,x1,y1 = int(x0),int(y0),int(np.ceil(x1)),int(np.ceil(y1))
        cy = (y0+y1)/2; h = y1-y0
        roi = img[y0:y1, x0:x1]
        nh = max(2, int(round(h*scale)))
        sq = cv2.resize(roi, (x1-x0, nh), interpolation=cv2.INTER_AREA)
        skin_above = img[y0-h:y0, x0:x1].reshape(-1,3).mean(0)
        out[y0:y1, x0:x1] = skin_above
        top = int(round(cy - nh/2)); out[top:top+nh, x0:x1] = sq
        # soften the patch edges
        blur = cv2.GaussianBlur(out[y0-2:y1+2, x0-2:x1+2], (5,5), 0)
        out[y0-2:y1+2, x0-2:x1+2] = blur
    cv2.imwrite(name, out)
    print(name, 'scale', scale, 'EAR', run(out)[1])
