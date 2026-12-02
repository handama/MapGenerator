"""Geometric style review on ordered native ports, in map-cell coordinates.

Complex numbers represent XY positions. The real and imaginary parts are map
X and Y. Fits use both coordinates and retain traversal order at equal distance
intervals. A traversal that reverses on the same circle is measurable as error.
"""
import math

import numpy as np
from MeasureShoreRuns import directed_summary


MIN_SPAN, MAX_SPAN = 10, 30
DEFAULT_THRESHOLD = 80
SUSTAINED_SPAN = 40


class Contour:
    def __init__(self, points, closed):
        z = np.array([complex(x, y) for x, y in points])
        z = z[np.r_[True, np.abs(np.diff(z)) > 1e-8]] if len(z) else z
        self.closed = closed
        self.length = 0.
        if len(z) < 2:
            return
        if closed and z[0] != z[-1]:
            z = np.r_[z, z[0]]
        distance = np.r_[0., np.cumsum(np.abs(np.diff(z)))]
        if distance[-1] < MIN_SPAN:
            return
        # Smooth only tile-scale teeth. Odd reflection preserves the open
        # endpoints and a straight incoming slope. Closed rings wrap exactly.
        stations = np.linspace(0., distance[-1], math.ceil(2*distance[-1]-1e-9)+1)
        raw = np.interp(stations, distance, z)
        offsets = np.arange(-4, 5) * stations[1]
        kernel = np.exp(-.5*(offsets/.95)**2)
        padded = (np.pad(raw[:-1], 4, mode="wrap") if closed else
                  np.pad(raw, 4, mode="reflect", reflect_type="odd"))
        smooth = np.convolve(padded, kernel/kernel.sum(), mode="valid")
        if closed:
            smooth = np.r_[smooth, smooth[0]]
        cumulative = np.r_[0., np.cumsum(np.abs(np.diff(smooth)))]
        unique = np.r_[True, np.diff(cumulative) > 1e-9]
        self.distance = cumulative[unique]
        self.spine = smooth[unique]
        self.raw_stations = stations[unique]
        self.port_stations, self.ports = distance, z
        self.length = self.distance[-1]

    def at(self, stations):
        at = stations % self.length if self.closed else stations
        return np.interp(at, self.distance, self.spine)

    def native_intervals(self, start, span):
        """Raw arc-length intervals on the exported path, including a ring's seam."""
        start = start % self.length if self.closed else start
        end = start+span
        parts = [(start, min(self.length, end))]
        if self.closed and end > self.length+1e-8:
            parts.append((0., end-self.length))
        return [np.interp([a, b], self.distance, self.raw_stations) for a, b in parts]

    def native_trace(self, start, span):
        # Keep the actual vertices (including the +2 ramp tread), interpolating
        # only the ends of the selected window.
        path = []
        for lo, hi in self.native_intervals(start, span):
            if not path:
                path.append(np.interp(lo, self.port_stations, self.ports))
            left = np.searchsorted(self.port_stations, lo, side="right")
            right = np.searchsorted(self.port_stations, hi, side="left")
            path.extend(self.ports[left:right])
            path.append(np.interp(hi, self.port_stations, self.ports))
        return [xy(p) for p in path]

    def starts(self, span):
        if self.length+1e-8 < span:
            return np.empty(0)
        if self.closed:
            return np.linspace(0, self.length, math.ceil(self.length-1e-9), endpoint=False)
        last = max(0., self.length-span)
        return np.linspace(0, last, math.ceil(last-1e-9)+1)


def heading(a, b):
    return np.degrees(np.angle(b*a.conj()))


def errors(points, model):
    deviation = np.abs(points-model)
    rms = np.sqrt(np.mean(deviation**2, axis=1))
    peak = deviation.max(axis=1)
    # Four-cell secants ignore a single native corner. A persistent change
    # of bearing or a concentrated elbow still disagrees with a smooth model.
    actual = points[:, 4:]-points[:, :-4]
    ideal = model[:, 4:]-model[:, :-4]
    angles = np.abs(heading(ideal, actual))
    angles = np.where((np.abs(ideal) < 1e-7) | (np.abs(actual) < 1e-7), 180., angles)
    rms_angle = np.sqrt(np.mean(angles**2, axis=1))
    worst_angle = angles.max(axis=1)
    score = 100*np.exp(-.5*((rms/1.35)**2 + (peak/2.6)**2
                            + (rms_angle/25.)**2 + (worst_angle/42.)**2))
    return score, rms, peak


def line_fit(points):
    t = np.arange(points.shape[1]) - (points.shape[1]-1)/2
    center = points.mean(axis=1)
    speed = (points*t).sum(axis=1)/(t*t).sum()
    model = center[:, None] + speed[:, None]*t
    return (*errors(points, model), model, speed)


def arc_fit(points):
    # Center before solving for the algebraic least-squares circle, so the
    # world origin cannot affect the result. Then measure geometric error
    # against a single circle traversed with linear angular progress.
    mean = points.mean(axis=1)
    q = points-mean[:, None]
    x, y = q.real, q.imag
    rr = x*x+y*y
    xx, yy, xy = (v.mean(axis=1) for v in (x*x, y*y, x*y))
    bx, by = (v.mean(axis=1)/2 for v in (rr*x, rr*y))
    det = xx*yy-xy*xy
    valid = det > 1e-8*(xx+yy)**2
    denom = np.where(valid, det, 1.)
    origin = mean + ((yy*bx-xy*by) + 1j*(xx*by-xy*bx))/denom
    vectors = points-origin[:, None]
    radius = np.abs(vectors).mean(axis=1)
    angles = np.unwrap(np.angle(vectors), axis=1)
    span = points.shape[1]-1
    t = np.arange(span+1)-span/2
    rate = (angles*t).sum(axis=1)/(t*t).sum()
    sweep = rate*span
    model = origin[:, None] + radius[:, None]*np.exp(1j*(angles.mean(axis=1)[:, None]+rate[:, None]*t))
    score, rms, peak = errors(points, model)
    # An almost straight trace cannot establish a useful radius at this
    # resolution. Also reject repeated laps around a circle.
    valid &= (radius*(1-np.cos(sweep/2)) >= .75) & (np.abs(sweep) <= 2*np.pi+.04)
    # A sharp elbow can sit close to a circle in position. Compare how the
    # turning is distributed among four quarters of the same fitted arc.
    cuts = np.rint(np.linspace(0, span, 5)).astype(int)
    def turns(path):
        legs = np.diff(path[:, cuts], axis=1)
        return heading(legs[:, :-1], legs[:, 1:])
    uneven = np.abs((turns(points)-turns(model)+180) % 360-180).max(axis=1)
    score *= np.exp(-.5*(uneven/24.)**2)
    return np.where(valid, score, 0.), rms, peak, model, radius, np.degrees(sweep), valid


def window_candidates(curve, threshold):
    candidates = []
    for span in range(MIN_SPAN, MAX_SPAN+1):
        starts = curve.starts(span)
        if not len(starts):
            break
        points = curve.at(starts[:, None] + np.arange(span+1))
        straight = line_fit(points)[0]
        circle = arc_fit(points)[0]
        scores = np.maximum(straight, circle)
        for i in np.flatnonzero(scores >= threshold):
            candidates.append((float(scores[i]), float(starts[i]), span))
    return candidates


def corner_candidates(curve, threshold, *, strong=False):
    # Test pivots at most half a cell apart. A pair has independent arm lengths
    # of 10..30 cells, giving 20..60 cells of evidence for the composite.
    # Smoothing an exact 10+10 right angle shortens each arm by a fraction
    # of a tile. The minimum supported length rounds to ten map cells.
    minimum = MIN_SPAN-.5
    if curve.length < 2*minimum:
        return []
    if curve.closed:
        pivots = np.linspace(0, curve.length, math.ceil(2*curve.length-1e-9), endpoint=False)
    else:
        pivots = np.linspace(minimum, curve.length-minimum, math.ceil(2*(curve.length-2*minimum)-1e-9)+1)
    local = curve.at(pivots[:, None]+np.array([-4., -1., 1., 4.]))
    change = heading(local[:, 1]-local[:, 0], local[:, 3]-local[:, 2])
    keep = np.abs(change) >= 18
    pivots, change = pivots[keep], change[keep]
    if not len(pivots):
        return []
    pivot_xy = curve.at(pivots)
    arms = []
    for sign in (-1, 1):
        fits = []
        for length in range(MIN_SPAN, min(MAX_SPAN, math.floor(curve.length-minimum+.5))+1):
            available = curve.length-minimum if curve.closed else (pivots if sign < 0 else curve.length-pivots)
            reach = np.broadcast_to(np.minimum(available, length), pivots.shape)
            points = curve.at(pivots[:, None]+sign*reach[:, None]*np.linspace(0, 1, length+1))
            score, _, _, model, direction = line_fit(points)
            valid = reach >= length-.5
            fits.append((length, reach, np.where(valid, score, -1), model[:, 0], sign*direction))
        arms.append(fits)
    # A circular bend turns gradually along both arms. A polygon vertex
    # concentrates almost the whole signed turn at their common endpoint.
    best = np.full(len(pivots), -np.inf)
    right_angle_found = np.zeros(len(pivots), dtype=bool)
    winners = [None]*len(pivots)
    for left, lreach, ls, lp, ld in arms[0]:
        for right, rreach, rs, rp, rd in arms[1]:
            turn = heading(ld, rd)
            angle = np.abs(turn)
            gap = np.maximum(np.abs(lp-pivot_xy), np.abs(rp-pivot_xy))
            mismatch = np.abs((turn-change+180) % 360-180)
            score = np.minimum(ls, rs)*np.exp(-.5*((gap/1.65)**2+(mismatch/22.)**2))
            if strong:
                # A shallow change is often the tangent of an ordinary bend.
                # Sharp 60..155-degree joints keep their full score.
                score *= 1-.12*np.clip((np.cos(np.radians(angle))-.5)/(math.cos(math.pi/6)-.5),0,1)
            square = score*np.exp(-.5*((angle-90.)/15.)**2)
            # Compare evidence length only after each pair has passed the
            # threshold. Longer arms can never rescue a low-scoring corner.
            near_right = square >= max(75., threshold)
            if strong:
                rank = score*(lreach+rreach)**2
                improves = (ls>=90) & (rs>=90) & (rank>best) & (score>=max(90,threshold))
            else:
                rank = np.where(near_right, square, score) + .18*(left+right)
                improves = (near_right & ~right_angle_found) | ((near_right == right_angle_found) & (rank > best))
            for i in np.flatnonzero((score >= threshold) & (angle >= 30) & (angle <= 155)
                                    & (turn*change > 0) & (lreach+rreach <= curve.length+1e-8) & improves):
                best[i] = rank[i]
                right_angle_found[i] = near_right[i]
                winners[i] = (float(score[i]), float(pivots[i]-lreach[i]), float(lreach[i]+rreach[i]), float(lreach[i]),
                              float(square[i]), float(180-angle[i]), float(ls[i]), float(rs[i]))
    # A digitized quarter-circle can contain a visibly kinked three-cell
    # step near its midpoint. Compare the preferred two-arm fit at each
    # pivot with a *single* smooth model over precisely the same support.
    # Batch by length so this extra comparison is only paid for likely bends.
    grouped = {}
    for item in winners:
        if item is not None:
            grouped.setdefault(round(item[2]), []).append(item)
    result = []
    for length, group in grouped.items():
        support = np.array([[item[1], item[2]] for item in group])
        pts = curve.at(support[:, :1]+support[:, 1:]*np.linspace(0, 1, length+1))
        simple = np.maximum(line_fit(pts)[0], arc_fit(pts)[0])
        for item, alternative in zip(group, simple):
            weight = min(1., (100.-alternative)/25.)
            if item[0]*weight >= (max(90, threshold) if strong else threshold):
                result.append((item[0]*weight, *item[1:4], item[4]*weight, *item[5:], alternative))
    return result


def representatives(candidates, curve, threshold, corners=False):
    # Suppress duplicate windows on the same chain. An elbow is localized
    # by its pivot, so two nearby corners of the same rectangle both survive.
    accepted = []
    occupied = set()
    def priority(w):
        axis = axis_kind(curve, w[1], w[2], corners)
        near_right = corners and w[4] >= max(75., threshold)
        score = w[4] if near_right else w[0]
        return not bool(axis), not near_right, -(score+(.18 if corners else .35)*w[2]), w[1]
    for item in sorted(candidates, key=priority):
        _, start, span, *_ = item
        if corners:
            pivot = start+item[3]
            gaps = (abs(pivot-(old[1]+old[3])) for old in accepted)
            if any((min(gap, curve.length-gap) if curve.closed else gap) < 4 for gap in gaps):
                continue
        else:
            # Use half-cell bins, including the wrap from the last station
            # to the first. Suppress windows already mostly represented.
            bins = {int(2*((start+i*.5) % curve.length)) for i in range(2*span)}
            if len(bins & occupied) > .55*len(bins):
                continue
            occupied.update(bins)
        accepted.append(item)
    return accepted


def xy(z):
    return [round(float(z.real), 3), round(float(z.imag), 3)]


def axis_kind(curve, start, span, corners):
    """Classify the unrounded native trace, including a ring seam or ramp.

    Every nonzero edge must lie exactly on a map axis. A corner has one
    change of axis and no reversal; short staircase teeth cannot qualify.
    """
    path = []
    for lo, hi in curve.native_intervals(start, span):
        if not path:
            path.append(np.interp(lo, curve.port_stations, curve.ports))
        left = np.searchsorted(curve.port_stations, lo, side="right")
        right = np.searchsorted(curve.port_stations, hi, side="left")
        path.extend(curve.ports[left:right])
        path.append(np.interp(hi, curve.port_stations, curve.ports))
    directions = []
    for delta in np.diff(path):
        if abs(delta) < 1e-7:
            continue
        if abs(delta.imag) < 1e-7:
            direction = ("x", 1 if delta.real > 0 else -1)
        elif abs(delta.real) < 1e-7:
            direction = ("y", 1 if delta.imag > 0 else -1)
        else:
            return None
        if not directions or directions[-1][0] != direction:
            directions.append([direction, abs(delta)])
        else:
            directions[-1][1] += abs(delta)
    # Smoothing a sharp endpoint can extend the mapped native support by
    # less than one cell onto the neighbouring side of a closed rectangle.
    # Trim only those terminal fragments; interior teeth remain disqualifying.
    if corners and len(directions) > 2:
        if directions[0][1] < 1.:
            directions.pop(0)
        if len(directions) > 2 and directions[-1][1] < 1.:
            directions.pop()
    if not corners and len(directions) == 1:
        return "axis_line"
    if corners and len(directions) == 2 and directions[0][0][0] != directions[1][0][0]:
        return "axis_right_angle"
    return None


def describe(curve, item, corners, ramps=()):
    score, start, span, *_ = item
    if corners:
        left = item[3]
        left_count = math.floor(left+.5)
        distances = np.r_[np.linspace(0, left, left_count+1),
                          left+np.linspace(0, span-left, math.floor(span-left+.5)+1)[1:]]
    else:
        distances = np.linspace(0,span,round(span)+1)
    stations = start+distances
    points = curve.at(stations)[None, :]
    result = {"score": round(score, 2), "span": round(span, 2), "station": round(start % curve.length, 3)}
    if corners:
        left, square, angle, ls, rs, simple = item[3:]
        result.update(model="corner", right_angle_score=round(square, 2), angle_deg=round(angle, 2),
                      pivot=xy(points[0, left_count]), arms=[round(left, 2), round(span-left, 2)],
                      arm_scores=[round(ls, 2), round(rs, 2)], single_model_score=round(simple, 2))
        near = line_fit(points[:, :left_count+1])[3][0]
        far = line_fit(points[:, left_count:])[3][0]
        result["fit"] = [xy(near[0]), xy(near[-1]), xy(far[0]), xy(far[-1])]
    else:
        line, arc = line_fit(points), arc_fit(points)
        circular = arc[0][0] > line[0][0]
        fit = arc if circular else line
        result.update(model="arc" if circular else "line", line_score=round(line[0][0], 2),
                      arc_score=round(arc[0][0], 2) if arc[-1][0] else None,
                      rms_cells=round(fit[1][0], 3), peak_cells=round(fit[2][0], 3))
        if arc[-1][0]:
            result.update(arc_radius=round(arc[4][0], 3), arc_sweep_deg=round(abs(arc[5][0]), 2))
        result["fit"] = [xy(p) for p in fit[3][0]]
    intervals = curve.native_intervals(start, span) if ramps else ()
    result["native_trace"] = curve.native_trace(start, span)
    result["axis_kind"] = axis_kind(curve, start, span, corners)
    result["ramp_ids"] = [i for i, lo, hi in ramps if any(
        min(hi, b)-max(lo, a) > 1e-7 for a, b in intervals)]
    result["start"], result["end"] = xy(points[0, 0]), xy(points[0, -1])
    # Use the reported geometric score and measured length of the whole
    # feature, including both arms of a corner. Keep detection and overlap
    # suppression unchanged so the same baseline population stays comparable.
    result["severity"] = round(result["score"] * result["span"]**2, 2)
    return result


def sustained_candidates(curve, threshold):
    """Fit a single model over increasingly long support, up to one lap."""
    if curve.length + 1e-8 < SUSTAINED_SPAN:
        return
    last = curve.length if curve.closed else max(0., curve.length - SUSTAINED_SPAN)
    starts = np.arange(0, last, 2.)
    if not curve.closed or not len(starts):
        starts = np.r_[starts, last]
    points = curve.at(starts[:, None] + np.arange(SUSTAINED_SPAN + 1))
    scores = np.maximum(line_fit(points)[0], arc_fit(points)[0])
    next_start = 0.
    for start, score in zip(starts, scores):
        if start < next_start or score < threshold:
            continue
        span = SUSTAINED_SPAN
        room = math.floor((curve.length if curve.closed else curve.length - start) + 1e-8)
        step = 4
        while span < room:
            probe = min(room, span + step)
            points = curve.at(start + np.arange(probe + 1))[None, :]
            quality = max(line_fit(points)[0][0], arc_fit(points)[0][0])
            if quality >= threshold:
                span, score = probe, quality
                step *= 2
            elif step > 1:
                step //= 2
            else:
                break
        yield float(score), float(start), span
        next_start = start + max(2, span - SUSTAINED_SPAN + 2)


def raw_runs(curve):
    """Maximal same-heading edges, including a run split at a closed chain's seam."""
    steps = np.diff(curve.ports)
    directions = steps / np.abs(steps)
    cuts = np.r_[0, np.flatnonzero(np.abs(np.diff(directions)) > 1e-7) + 1, len(steps)]
    result = [(curve.port_stations[a], curve.port_stations[b], directions[a]) for a,b in zip(cuts,cuts[1:])]
    if curve.closed and len(result) > 1 and abs(result[0][2] - result[-1][2]) <= 1e-7:
        result[0] = (result[-1][0] - curve.port_stations[-1], result[0][1], result[0][2])
        result.pop()
    return result


def raw_structure(curve, runs):
    """Evidence in real native ports, without smoothing away a short connector."""
    total = curve.port_stations[-1]
    def point(station):
        return np.interp(station % total if curve.closed else station, curve.port_stations, curve.ports)
    def wrap(legs):
        return legs + [(a+total, b+total, d) for a,b,d in legs] if curve.closed else legs

    arms = [leg for leg in runs if leg[1] - leg[0] >= 9.5]
    line = wrap(arms)
    for i in range(len(arms)):
        first, end, heading = line[i]
        segments = [end - first]
        fit = [point(first), point(end)]
        for a,b,d in line[i+1:i+len(arms)]:
            shift = (point(a) - point(end)) * heading.conjugate()
            if (a-end > 4+1e-8 or abs(d-heading) > 1e-7 or shift.real < -.01
                    or abs(shift.imag) > 2+1e-8):
                break
            fit.extend((point(a), point(b)))
            segments.append(b-a)
            end = b
        if len(segments) >= 2:
            yield "offset", first, end, 100., fit, dict(arms=[round(s, 2) for s in segments])

    # Repetition is translational, not rotational: a circle has changing
    # absolute bearings and a repeated closed motif has no forward advance.
    # Test every phase of a 2..6-leg motif, but walk no more than one lap.
    line = wrap(runs)
    next_start = {}
    for i in range(len(runs)):
        room = min(len(runs), len(line) - i)
        for period in range(2, min(6, room//3) + 1):
            if i < next_start.get(period, 0):
                continue
            base = line[i:i+period]
            first = base[0][0]
            length = base[-1][1] - first
            if length < 6 or abs(point(base[-1][1]) - point(first)) < .30*length:
                continue
            count = 1
            score_sum = 0.
            best = None
            while (count+1)*period <= room:
                group = line[i+count*period:i+(count+1)*period]
                quality = []
                for (a,b,d),(c,e,h) in zip(base,group):
                    heading_error = abs(h-d)**2  # squared chord distance for an 8° bearing tolerance
                    diff = abs((e-c)-(b-a))
                    if heading_error > .01947 or diff > max(.75, .18*(b-a)):
                        break
                    quality.append(100*(1-heading_error-diff/max(1., b-a)))
                if len(quality) != period:
                    break
                count += 1
                score_sum += sum(quality)
                last = group[-1][1]
                score = score_sum / ((count-1)*period)
                severity = score*(last-first)**2
                if count >= 3 and last-first >= 24 and score >= 80 and (best is None or severity > best[0]):
                    best = severity, score, last, count
            if best:
                _, score, last, count = best
                corners = [point(a) for a,_,_ in line[i:i+count*period]] + [point(last)]
                yield "repeat", first, last, score, corners, dict(period_legs=period, periods=count)
                if not curve.closed:
                    next_start[period] = i+(count-1)*period


def structure_match(curve, candidate, ramps):
    """Score in native cells; separately store span on the smoothed station axis."""
    model, lo, hi, score, fit, detail = candidate
    period = curve.port_stations[-1]
    def smooth(station):
        if curve.closed:
            cycles = math.floor(station/period)
            return cycles*curve.length + np.interp(station-cycles*period, curve.raw_stations, curve.distance)
        return np.interp(station, curve.raw_stations, curve.distance)
    start = smooth(lo)
    reach = smooth(hi) - start
    native = curve.native_trace(start, reach)
    spans = curve.native_intervals(start, reach)
    length = round(hi-lo, 2)
    score = round(score, 2)
    return dict(model=model, score=score, span=length, station=round(start % curve.length, 3),
                station_span=round(reach, 4), severity=round(score*length**2, 2), native_trace=native,
                start=native[0], end=native[-1], axis_kind=None, fit=[xy(z) for z in fit],
                ramp_ids=[i for i,a,b in ramps if any(min(b,y)-max(a,x)>1e-7 for x,y in spans)], **detail)


def _resumed_fit(curve, mids, left, right, gap, circular):
    """Score two shoulders against a common geometric support, ignoring travel time in the gap."""
    mids=np.asarray(mids)
    a,b=curve.at(mids-gap-left),curve.at(mids+gap+right)
    width=np.abs(b-a)
    axis=(b-a)/np.maximum(width,1e-12)
    origin=.5*(a+b)
    valid=width>=.64*(left+right+2*gap)
    if circular:
        pts=curve.at(mids[:,None]+[-gap-left*.5,-gap,gap,gap+right*.5])-origin[:,None]
        y=(pts*axis.conj()[:,None]).imag
        denom=2*(y*y).sum(axis=1)
        h=(y*(np.abs(pts)**2-.25*width[:,None]**2)).sum(axis=1)/np.maximum(denom,1e-12)
        center=origin+1j*axis*h
        radius=np.hypot(.5*width,h)
        valid&=(denom>=1.) & (radius-np.abs(h)>=.8)
        def distance(p):return np.abs(np.abs(p-center[:,None])-radius[:,None])
    else:
        near=curve.at(mids[:,None]-gap-np.linspace(0,left,5)).mean(axis=1)
        far=curve.at(mids[:,None]+gap+np.linspace(0,right,5)).mean(axis=1)
        axis=(far-near)/np.maximum(np.abs(far-near),1e-12)
        origin=.5*(near+far)
        def distance(p):return np.abs(((p-origin[:,None])*axis.conj()[:,None]).imag)
    residuals=[]
    angular=np.zeros(len(mids))
    angle_sum=np.zeros(len(mids));angle_samples=0
    for start,span in ((-gap-left,left),(gap,right)):
        p=curve.at(mids[:,None]+start+np.linspace(0,span,math.ceil(span/2)+1))
        residuals.append(distance(p))
        sec=p[:,2:]-p[:,:-2]
        tangent=(np.where(h>=0,1j,-1j)[:,None]*(.5*(p[:,2:]+p[:,:-2])-center[:,None])
                 if circular else axis[:,None])
        norm=np.abs(sec)*np.abs(tangent)
        cosine=(sec*tangent.conj()).real/np.maximum(norm,1e-12)
        valid&=(norm.min(axis=1)>=1e-8) & (cosine.min(axis=1)>=.9510565163)
        turn=np.maximum(0.,2-2*cosine)
        angular=np.maximum(angular,turn.max(axis=1))
        angle_sum+=turn.sum(axis=1);angle_samples+=turn.shape[1]
    e=np.concatenate(residuals,axis=1)
    rms2=(e*e).mean(axis=1);peak=e.max(axis=1)
    # Compare the signed incoming/outgoing bearings with model transport
    # across the interruption. Individually near-tangent shoulders can
    # otherwise hide a genuine change of bearing at the far end.
    outer_l,inner_l,inner_r,outer_r=curve.at(mids[:,None]+[-gap-6,-gap,gap,gap+6]).T
    in_tan=1j*(.5*(outer_l+inner_l)-center) if circular else axis
    out_tan=1j*(.5*(outer_r+inner_r)-center) if circular else axis
    bearing=(outer_r-inner_r)*out_tan.conj()*((inner_l-outer_l)*in_tan.conj()).conj()
    valid&=bearing.real>=.9902680687*np.abs(bearing)
    excursion=distance(curve.at(mids[:,None]+np.linspace(-gap,gap,11)[1:-1])).max(axis=1)
    valid&=(rms2<=.35**2) & (peak<=.65) & (excursion>=.9) & (excursion<=3.25)
    score=100*np.exp(-.5*(rms2/1.1**2+peak**2/1.6**2+3282.806350011744*(.5*angular+.5*angle_sum/angle_samples)/28**2))
    return np.where(valid,score,0.)


def resumed_matches(curve, threshold=90, ramps=()):
    """Large shoulders returning to one line/circle after a brief local excursion.

    Report this supplemental class separately so historical line, arc, corner,
    offset and repeat counts can still be reconstructed on the same saved map.
    """
    shoulder=14.
    if curve.length<2*shoulder+6:
        return []
    gap=min(5.,.5*curve.length-shoulder)
    lo=0 if curve.closed else shoulder+gap
    hi=curve.length if curve.closed else curve.length-lo
    mids=np.arange(lo,hi,2.)
    if not curve.closed:mids=np.r_[mids,hi]
    l,r=curve.at(mids-gap),curve.at(mids+gap)
    mids=mids[np.abs(((curve.at(mids)-l)*(r-l).conj()).imag)>.65*np.abs(r-l)]
    hits=[]
    for arc in (False,True):
        if not len(mids):break
        cutoff=max(92 if arc else 90,threshold)
        scores=_resumed_fit(curve,mids,shoulder,shoulder,gap,arc)
        for i in np.flatnonzero(scores>=cutoff):
            mid=mids[i];score=scores[i];left=right=shoulder
            for side in (0,1):
                available=(curve.length-2*gap-(left if side else right) if curve.closed
                           else curve.length-mid-gap if side else mid-gap)
                arm=right if side else left
                while arm<min(30,available)-1e-6:
                    nxt=min(arm+4,30,available)
                    test=_resumed_fit(curve,[mid],left if side else nxt,nxt if side else right,gap,arc)[0]
                    if test<cutoff:break
                    arm,score=nxt,test
                    if side:right=arm
                    else:left=arm
            span=left+right+2*gap
            start=(mid-gap-left)%curve.length if curve.closed else max(0.,mid-gap-left)
            intervals=curve.native_intervals(start,span)
            # Draw the same supporting line/circle that the shoulders passed.
            a,b=curve.at(mid-gap-left),curve.at(mid+gap+right)
            if arc:
                axis=(b-a)/abs(b-a);origin=.5*(a+b)
                q=curve.at(mid+np.array([-gap-left*.5,-gap,gap,gap+right*.5]))-origin
                y=(q*axis.conj()).imag
                h=np.sum(y*(np.abs(q)**2-.25*abs(b-a)**2))/(2*np.sum(y*y))
                center=origin+1j*axis*h
                sweep=np.angle((b-center)/(a-center))
                fit=center+(a-center)*np.exp(1j*np.linspace(0,sweep,21))
            else:
                near=curve.at(mid-gap-np.linspace(0,left,5)).mean()
                far=curve.at(mid+gap+np.linspace(0,right,5)).mean()
                axis=(far-near)/abs(far-near)
                fit=[near+((p-near)*axis.conj()).real*axis for p in (a,b)]
            hits.append(dict(model='resumed_arc' if arc else 'resumed_line',station=round(start,3),
                span=round(span,2),score=round(score,2),severity=round(round(score,2)*round(span,2)**2,2),
                arms=[round(left,2),round(right,2)],gap=round(2*gap,2),gap_center=xy(curve.at(mid)),gap_station=round(mid,3),
                start=xy(curve.at(start)),end=xy(curve.at(start+span)),axis_kind=None,
                native_trace=curve.native_trace(start,span),fit=[xy(z) for z in fit],
                ramp_ids=[i for i,a,b in ramps if any(min(hi,b)-max(lo,a)>1e-7 for lo,hi in intervals)]))
    selected=[]
    for hit in sorted(hits,key=lambda h:-h['severity']):
        distances=[abs(hit['gap_station']-h['gap_station']) for h in selected]
        if all((min(d,curve.length-d) if curve.closed else d)>6 for d in distances):
            selected.append(hit)
    return selected


def actionable_matches(curve, threshold=DEFAULT_THRESHOLD, ramps=(), *, include_resumed=True):
    """Rank and deduplicate by score × full length² on one physical chain."""
    threshold = max(DEFAULT_THRESHOLD, threshold)
    if not curve.length or curve.port_stations[-1] < 19:
        return []
    hits = [describe(curve, item, False, ramps) for item in sustained_candidates(curve, threshold)]
    hits.extend(describe(curve, item, True, ramps) for item in corner_candidates(curve, threshold, strong=True))
    structures = raw_structure(curve, raw_runs(curve))
    hits.extend(structure_match(curve, item, ramps) for item in structures if item[3] >= threshold)
    accepted = []
    regions = []
    pivots = []
    for hit in sorted(hits, key=lambda h: (-h["severity"], -h["score"])):
        start = hit["station"]
        end = start + hit.get("station_span", hit["span"])
        bins = {i % math.ceil(2*curve.length) for i in range(math.floor(2*start), math.ceil(2*end))}
        if hit["model"] == "corner":
            pivot = (start + hit["arms"][0]) % curve.length
            gaps = [abs(pivot-p) for p in pivots]
            if any((min(g,curve.length-g) if curve.closed else g)<4 for g in gaps):
                continue
        for previous, region in zip(accepted, regions):
            if previous["model"] == hit["model"] == "corner":
                continue
            if len(bins & region) > .55*len(bins):
                if hit["model"] in ("offset", "repeat") and previous["model"] != hit["model"]:
                    evidence = previous.setdefault("supporting_evidence", [])
                    # Keep the longest explicit port motif at this site. Its
                    # severity is not counted a second time in map totals.
                    if not any(other["model"] == hit["model"] for other in evidence):
                        evidence.append({k:v for k,v in hit.items() if k not in ("fit", "native_trace")})
                break
        else:
            if hit["model"] == "corner":
                pivots.append(pivot)
            regions.append(bins)
            accepted.append(hit)
    if include_resumed:
        for hit in resumed_matches(curve, threshold, ramps):
            # Preserve every historical primary model. Attach coincident
            # evidence to it; a new site earns a separate rank only once.
            start=hit['station']
            bins={i%math.ceil(2*curve.length) for i in range(math.floor(2*start),math.ceil(2*(start+hit['span'])))}
            for previous,region in zip(accepted,regions):
                if len(bins&region)>.55*len(bins):
                    previous.setdefault('supporting_evidence',[]).append({k:v for k,v in hit.items() if k not in ('native_trace','fit')})
                    break
            else:
                accepted.append(hit);regions.append(bins)
    return sorted(accepted,key=lambda h:-h['severity'])


def broad_windows(curve, span):
    """Measure the broad envelope without changing the frozen 10..30-cell score.

    Peak is the largest normal distance to the least-squares axis. Band is the
    full width of the narrowest parallel strip containing 51% of sampled points.
    Both are in map cells. A narrow meander can have excellent local fit scores
    and still occupy one straight strip over a much larger distance.
    """
    starts = curve.starts(span)
    if not len(starts):
        return None
    # Evaluate every ten cells. An open bank's terminal window also matters.
    sample = starts[::10]
    if not curve.closed and sample[-1] != starts[-1]:
        sample = np.r_[sample, starts[-1]]
    points = curve.at(sample[:, None]+np.arange(span+1))
    q = points-points.mean(axis=1, keepdims=True)
    # The angle of the principal axis of a 2-D point cloud is half the
    # argument of its centered complex second moment (orthogonal line fit).
    axis = .5*np.angle((q*q).sum(axis=1))
    across = np.sort((q*np.exp(-1j*axis[:, None])).imag, axis=1)
    keep = math.ceil(.51*across.shape[1])
    width = (across[:, keep-1:]-across[:, :across.shape[1]-keep+1]).min(axis=1)
    peak = np.maximum(-across[:, 0], across[:, -1])
    return sample, peak, width


def native_edges(path, base_level):
    """Divide native half-cell lines at their common lattice points.

    A two-cell straight may change TMP or be split into two shorter straights.
    An undirected primitive edge still describes the same visible geometry.
    Ramps contribute their real flanks and middle tread just as in review().
    """
    points = [(round(2*x), round(2*y)) for x, y in path["points"]]
    if path["closed"] and points and points[-1] != points[0]:
        points.append(points[0])
    level = path["datum"] - base_level
    for a, b in zip(points, points[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        steps = math.gcd(dx, dy)
        if not steps:
            continue
        dx, dy = dx//steps, dy//steps
        length = .5*math.hypot(dx, dy)
        x, y = a
        for _ in range(steps):
            start, end = (x,y), (x+dx,y+dy)
            yield (path["kind"], level, min(start,end), max(start,end)), length
            x, y = end


def compare_stage(previous, paths, matches, previous_base, current_base):
    """Attribute a final fit to the earlier native geometry of this same run."""
    old = {key for path in previous for key, _ in native_edges(path, previous_base)}
    by_chain = {}
    for hit in matches:
        by_chain.setdefault(hit["chain"], []).append(hit)
    counts = {}
    for chain, hits in by_chain.items():
        path = paths[chain]
        curve = Contour(path["points"], path["closed"])
        stations = [0.]
        retained = [0.]
        for edge, length in native_edges(path, current_base):
            stations.append(stations[-1]+length)
            retained.append(retained[-1]+(length if edge in old else 0.))
        # Fractional fit endpoints live on the smoothed curve. Map them
        # back to native arc length, including both parts of a wrapped fit.
        for hit in hits:
            intervals = curve.native_intervals(hit["station"], hit.get("station_span",hit["span"]))
            total = sum(b-a for a,b in intervals)
            kept = sum(np.diff(np.interp([a,b], stations, retained))[0] for a,b in intervals)
            share = float(kept/total)
            hit["prior_geometry_fraction"] = round(share, 4)
            key = "retained" if share >= 1-1e-6 else "new" if share < 1e-6 else "partial"
            tally = counts.setdefault(path["kind"], {"retained": 0, "partial": 0, "new": 0})
            tally[key] += 1
    return counts


def review(paths, threshold=DEFAULT_THRESHOLD, *, include_resumed=True):
    matches = []
    actionable = []
    ramps = []
    # Count smoothed length only on traceable chains eligible for a window.
    # A map with fewer cliffs or longer gaps otherwise appears to improve
    # even if its remaining banks are equally simple.
    traced_length = {}
    spread = {}
    for chain, path in enumerate(paths):
        spans = []
        if path.get("ramp_spans"):
            points = np.asarray(path["points"], dtype=float)
            stations = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
            for r in path["ramp_spans"]:
                first, last = r["first"], r["last"]
                spans.append((len(ramps), stations[first], stations[last]))
                ramps.append(dict(chain=chain, datum=path["datum"], middle_cells=r["middle_cells"],
                                  trace=path["points"][first:last+1]))
        curve = Contour(path["points"], path["closed"])
        kind = path["kind"]
        if curve.length < MIN_SPAN-1e-8:
            continue
        traced_length[kind] = traced_length.get(kind, 0.) + curve.length
        for span in (50, 80, 120):
            measured = broad_windows(curve, span)
            if measured is None:
                continue
            starts, peaks, widths = measured
            values = spread.setdefault((kind, span), [])
            values.extend((float(peak), float(width), chain, float(start))
                          for peak, width, start in zip(peaks, widths, starts))
        for corners, candidates in ((False, window_candidates(curve, threshold)),
                                    (True, corner_candidates(curve, threshold))):
            for item in representatives(candidates, curve, threshold, corners):
                matches.append(dict(chain=chain, terrain=path["kind"], datum=path["datum"],
                                    **describe(curve, item, corners, spans)))
        actionable.extend(dict(chain=chain,terrain=kind,datum=path["datum"],**hit)
                          for hit in actionable_matches(curve,threshold,spans,include_resumed=include_resumed))
    broad = {}
    for (kind, span), values in spread.items():
        peaks, widths, _, _ = zip(*values)
        peak, width, chain, station = min(values)
        broad.setdefault(kind, {})[span] = dict(
            windows=len(values), median_peak_cells=round(float(np.median(peaks)), 3),
            median_half_band_cells=round(float(np.median(widths)), 3),
            narrowest_by_peak=dict(chain=chain, station=round(station, 2),
                                   peak_cells=round(peak, 3), half_band_cells=round(width, 3)))
    return {"version": 5, "ramps": ramps, "threshold": threshold, "single_span": [MIN_SPAN, MAX_SPAN], "corner_arm": [MIN_SPAN, MAX_SPAN],
            "chains": len(paths), "traced_cells": {k: round(v, 3) for k, v in traced_length.items()},
            "broad_windows": broad, "directed_runs": directed_summary(paths),
            "actionable":sorted(actionable,key=lambda h:(-h["severity"],-h["score"])),
            "legacy_actionable_total_severity":round(sum(h["severity"] for h in actionable if not h["model"].startswith("resumed_")),2),
            "resumed_diagnostics":[dict(chain=h["chain"],terrain=h["terrain"],model=e["model"],span=e["span"],
                                        score=e["score"],severity=e["severity"],gap_center=e["gap_center"],primary=e is h)
                                   for h in actionable for e in [h,*h.get("supporting_evidence",[])]
                                   if e["model"].startswith("resumed_")],
            "actionable_total_severity":round(sum(h["severity"] for h in actionable),2),
            "total_severity": round(sum(m["severity"] for m in matches), 2),
            "matches": sorted(matches, key=lambda f: (not bool(f["axis_kind"]), -f["severity"], -f["score"], -f["span"]))}


def preview(paths, report, output, title):
    """Map coordinates at left; the same native port traces in detail at right."""
    from PIL import Image, ImageDraw, ImageFont

    image = Image.new("RGB", (1240, 720), "#fbf9f4")
    draw = ImageDraw.Draw(image)
    def text(at, message, size, color="#273e3a"):
        for family in ("msyh.ttc", "DejaVuSans.ttf"):
            try:
                font = ImageFont.truetype(family, size)
                break
            except OSError:
                font = None
        draw.text(at, message, font=font, fill=color)

    def coordinates(points, box, max_scale=1000):
        xs, ys = zip(*points)
        min_x, min_y = min(xs), min(ys)
        w, h = max(xs)-min_x, max(ys)-min_y
        x, y, width, height = box
        scale = min(width/max(.1, w), height/max(.1, h), max_scale)
        return lambda p: (x+(width-w*scale)/2+(p[0]-min_x)*scale,
                          y+(height-h*scale)/2+(p[1]-min_y)*scale)

    colors = {"shore": "#21847b", "cliff": "#a45c39"}
    focus = report.get("actionable", report["matches"])
    ramp_color = "#74498b"
    all_points = [p for chain in paths for p in chain["points"]]
    text((18, 12), f"{title}   水岸与悬崖的宏观轮廓", 25)
    text((20, 50), f"地图格坐标   ·   命中分数 ≥ {report['threshold']:g}   ·   绿色为水岸，棕色为悬崖，紫色为坡口", 15)
    project = coordinates(all_points or [(0, 0)], (18, 95, 540, 540))
    for chain in paths:
        if len(chain["points"]) >= 2:
            draw.line([project(p) for p in chain["points"]], fill="#cccec0", width=1)
    for m in focus:
        draw.line([project(p) for p in m["native_trace"]], fill=colors[m["terrain"]], width=2)
    ramps = report.get("ramps", [])
    for ramp in ramps:
        draw.line([project(p) for p in ramp["trace"]], fill=ramp_color, width=2)

    examples = []
    for domain in ("shore", "cliff"):
        for models in (("line","resumed_line"), ("arc","resumed_arc"), ("corner", "offset", "repeat")):
            pool = [m for m in focus if m["terrain"] == domain and m["model"] in models]
            examples.append(max(pool, key=lambda m: m["severity"], default=None))
    for index, m in enumerate(examples):
        if m:
            trace = m["native_trace"]
            x, y = project(m.get("pivot", trace[len(trace)//2]))
            draw.ellipse((x-10, y-10, x+10, y+10), fill="#344946")
            text((x-5, y-10), str(index+1), 14, "white")
    labels = {"line": "直线", "arc": "圆弧", "corner": "折线", "offset": "同向错位", "repeat": "重复节律",
              "resumed_line": "回到同一直线", "resumed_arc": "回到同一圆弧"}
    for i, m in enumerate(examples):
        x, y = 587+(i%3)*216, 90+(i//3)*275
        draw.line((x, y, x+200, y), fill="#bdc7bd")
        kind = "水岸" if i < 3 else "悬崖"
        text((x, y+9), f"{i+1}   {kind} · {('直线', '圆弧', '组合形状')[i%3]}", 17)
        if not m:
            text((x, y+80), "无达阈值区段", 15)
            continue
        trace, fit = m["native_trace"], m["fit"]
        local = coordinates(trace+fit, (x+8, y+51, 181, 128), 9)
        draw.line([local(p) for p in trace], fill=colors[m["terrain"]], width=5)
        for leg in ([fit[:2], fit[2:]] if m["model"] == "corner" else [fit]):
            draw.line([local(p) for p in leg], fill="#242a32", width=1)
        centers = {tuple(p) for j in m.get("ramp_ids", ()) for p in ramps[j]["trace"][1:-1]}
        for p in trace:
            if tuple(p) in centers:
                cx, cy = local(p)
                draw.ellipse((cx-2.5,cy-2.5,cx+2.5,cy+2.5), fill=ramp_color)
        text((x, y+189), f"{labels[m['model']]} {m['score']:.1f} 分   ·   {m['span']} 格", 14)
        if m["model"] == "corner":
            text((x, y+213), f"{m['angle_deg']:.0f}°   近直角 {m['right_angle_score']:.1f} 分", 14)
        elif m["model"] == "arc":
            text((x, y+213), f"半径 {m['arc_radius']:.1f} 格", 14)
    text((20, 671), "各栏展示严重度最高的区段。彩线为实测，细黑线为拟合，紫点标出坡口内相对崖底 +2 的格心。", 16)
    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output, format="PNG")
