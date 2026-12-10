#!/usr/bin/env python3
"""Write a 20x20 m test map (0.05 m/cell) with a wall and a gap, as PGM + YAML."""
import sys
out = sys.argv[1]
res, n = 0.05, 400
img = [[254] * n for _ in range(n)]
for j in range(n):
    for i in range(n):
        x, y = i * res, (n - 1 - j) * res
        border = i < 4 or j < 4 or i >= n - 4 or j >= n - 4
        wall = 11.0 <= x <= 11.5 and not (9.0 <= y <= 11.0)
        if border or wall:
            img[j][i] = 0
with open(out + '.pgm', 'wb') as f:
    f.write(b'P5\n%d %d\n255\n' % (n, n))
    f.write(bytes(v for row in img for v in row))
with open(out + '.yaml', 'w') as f:
    f.write('image: %s.pgm\nresolution: %.2f\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.196\n' % (out.split('/')[-1], res))
