"""Grid range sensor and conservative scan matching (no access to ground truth)."""

CARDINAL = ((1, 0), (-1, 0), (0, 1), (0, -1))
DIAGONAL = ((1, 1), (1, -1), (-1, 1), (-1, -1))


def scan(grid, pos, directions=4):
    width, height = len(grid[0]), len(grid)
    values = []
    for dx, dy in (CARDINAL + DIAGONAL if directions == 8 else CARDINAL):
        x, y = pos
        distance = 0
        while True:
            x, y = x + dx, y + dy
            if not (0 <= x < width and 0 <= y < height) or grid[y][x] == '#':
                values.append(distance)
                break
            distance += 1
    return tuple(values)


def candidates(grid, reading):
    signature = tuple(reading)
    return [(x, y) for y, row in enumerate(grid) for x, c in enumerate(row)
            if c != '#' and scan(grid, (x, y), len(signature)) == signature]

def approximate_candidates(grid,reading,error_limit,minimum_separation):
    """Match noisy scans only when the nearest predicted signature is clearly unique."""
    if not error_limit:
        return candidates(grid,reading)
    scores=[]
    for y,row in enumerate(grid):
        for x,value in enumerate(row):
            if value=='#':
                continue
            predicted=scan(grid,(x,y),len(reading))
            scores.append((sum(abs(a-b) for a,b in zip(reading,predicted))/len(reading),(x,y)))
    scores.sort()
    if not scores or scores[0][0]>error_limit:
        return []
    best=scores[0][0]
    return [position for error,position in scores if error-best < max(minimum_separation,1e-8)]
