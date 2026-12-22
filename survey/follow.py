"""Whether the live picture still follows the walk being recorded.

The finished map can only place a view that overlaps the views before it. While a walk records, each picture looked at
is matched with the last view that was followed: enough features that agree on one camera motion, and the walk goes on
from it. When pictures stop matching for LOST_AFTER seconds, the walk is lost, and it stays lost until a picture matches
any view followed so far, so the person can carry the camera back. If they walk on instead, the pictures since then can
become the longer part: the map keeps the longest part, so that one is the walk from then on (and a false start doesn't
hold the rest of it back). The live map may lag behind, so it only says where the camera is, never that it is lost.
"""
import cv2
import numpy as np

MIN_INLIERS = 18        # features agreeing on one camera motion; two unrelated pictures reach up to about 15 by chance
RATIO = .8              # a match must be this much closer than the next best
MAX_ERROR_PX = 2.0
LOST_AFTER = 1.5        # seconds without a match
KEEP = 160              # followed views kept to come back to
NEAR, SEARCH = 3, 6     # views compared with a picture that doesn't match the last one; and, once lost, how many older


def features(gray):
    """More and fainter features than the map's index (localize.py): a dim, plain room still has to give enough."""
    keys, descriptors = cv2.SIFT_create(nfeatures=2500, contrastThreshold=.01).detectAndCompute(gray, None)
    return np.asarray([k.pt for k in keys], np.float32).reshape(-1, 2), descriptors


class View:
    def __init__(self, stamp, jpeg, focal):
        gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise ValueError("Unreadable picture")
        self.stamp, self.jpeg = stamp, jpeg
        self.pixels, self.descriptors = features(gray)
        # Directions through an equidistant fisheye with the map's first guess of the lens, as points on a flat image.
        # Past 80° off axis a flat image has no room: those features are left out.
        height, width = gray.shape
        centred = (self.pixels - (width/2, height/2))/focal
        angle = np.linalg.norm(centred, axis=1)
        self.usable = angle < np.deg2rad(80)
        stretch = np.where(angle > 1e-6, np.tan(np.minimum(angle, np.deg2rad(80)))/np.maximum(angle, 1e-6), 1)
        self.flat = (centred*stretch[:, None]).astype(np.float64)


def shared(a, b, focal):
    """Pixels of b that match a and agree on one camera motion between them."""
    if a.descriptors is None or b.descriptors is None or len(a.descriptors) < 2 or len(b.descriptors) < 2:
        return np.empty((0, 2))
    closest = {}                        # one match for each point of a: many on the same one would agree on any motion
    for m, *other in cv2.BFMatcher().knnMatch(b.descriptors, a.descriptors, k=2):
        if (other and m.distance < RATIO*other[0].distance and b.usable[m.queryIdx] and a.usable[m.trainIdx]
                and (m.trainIdx not in closest or m.distance < closest[m.trainIdx].distance)):
            closest[m.trainIdx] = m
    pairs = list(closest.values())
    if len(pairs) < MIN_INLIERS:
        return np.empty((0, 2))
    here, there = [m.queryIdx for m in pairs], [m.trainIdx for m in pairs]
    _, mask = cv2.findEssentialMat(b.flat[here], a.flat[there], np.eye(3), method=cv2.USAC_DEFAULT, prob=.999,
                                   threshold=MAX_ERROR_PX/focal)
    return np.empty((0, 2)) if mask is None else b.pixels[here][mask.ravel() > 0]


class Follower:
    def __init__(self, focal, lost_after=LOST_AFTER):
        self.focal, self.lost_after = focal, lost_after
        self.views = []             # followed views, oldest first; the last one is what the next picture is matched with
        self.length = 0             # how many there have been (the old ones are thinned out)
        self.aside = []             # while lost: the latest pictures that follow each other
        self.lost = False
        self.pixels = np.empty((0, 2))
        self.turn = 0

    def matches(self, view):
        """The pixels a picture shares with the walk: with its last views, and once lost with any earlier one."""
        known = self.views[:-NEAR-1:-1]
        if self.lost:                           # (a few of the older ones each time, so every picture is quick)
            older = self.views[:-NEAR]
            step = max(1, -(-len(older)//SEARCH))
            self.turn = (self.turn + 1) % step
            known += older[self.turn::step]
        best = np.empty((0, 2))
        for other in known:
            found = shared(other, view, self.focal)
            if len(found) > len(best):
                best = found
            if len(best) >= MIN_INLIERS:
                break
        return best

    def see(self, stamp, jpeg):
        """Look at one picture (stamp in seconds). True while the walk is followed."""
        view = View(stamp, jpeg, self.focal)
        if not self.views:
            if len(view.pixels) >= MIN_INLIERS:
                self.views, self.length = [view], 1
            self.pixels = view.pixels[:0]
            return True
        self.pixels = self.matches(view)
        if len(self.pixels) >= MIN_INLIERS:
            self.lost, self.aside = False, []
            self.views.append(view)
            self.length += 1
            if len(self.views) > KEEP:          # thin out the old ones, keeping the whole walk covered
                del self.views[1:KEEP//2:2]
        elif stamp - self.views[-1].stamp >= self.lost_after:
            self.lost = True
            on = self.aside and len(shared(self.aside[-1], view, self.focal)) >= MIN_INLIERS
            self.aside = self.aside + [view] if on else [view]
            if len(self.aside) > self.length:   # (the longer part is the one the map keeps)
                self.views, self.length, self.aside, self.lost = self.aside, len(self.aside), [], False
        return not self.lost

    @property
    def last_picture(self):
        return self.views[-1].jpeg if self.views else None
