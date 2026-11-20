import sys
sys.path.insert(0, 'pi_stack/tools')
import glob
import cv2
import camera_calibrate as cc

for p in sorted(glob.glob('/home/rsi-bd-11/dase7503/debug/f_*.png'))[:4]:
    img = cv2.imread(p)
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    for ds in (1, 2):
        c = cc.find_corners(g, 7, 5, ds)
        if c is None:
            print(p.split('/')[-1], 'ds', ds, 'NONE')
        else:
            a = cv2.contourArea(c.reshape(-1, 1, 2))
            print(p.split('/')[-1], 'ds', ds, 'ok area %.3f%%' % (100 * a / (img.shape[0] * img.shape[1])),
                  'shape', c.shape, c.dtype)
    # plain detect without FAST_CHECK
    ok, cor = cv2.findChessboardCorners(g, (7, 5),
                                        cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    print(p.split('/')[-1], 'no-fast full', ok)
