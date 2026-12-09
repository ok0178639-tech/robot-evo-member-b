"""Create a dependency-free SVG view of the completed simulation."""
from html import escape


def render(sim):
    size = 36
    width, height = len(sim.grid[0])*size, len(sim.grid)*size
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
             '<rect width="100%" height="100%" fill="#f1f5f9"/>']
    for y, row in enumerate(sim.grid):
        for x, cell in enumerate(row):
            if cell == '#':
                parts.append(f'<rect x="{x*size}" y="{y*size}" width="{size}" height="{size}" fill="#334155"/>')
    points = ' '.join(f'{x*size+size/2},{y*size+size/2}' for x,y in sim.path)
    if sim.curving:
        def coordinates(p):
            return f'{(p[0]+.5)*size:.4f} {(p[1]+.5)*size:.4f}'
        for move in sim.executed:
            pieces=move['pieces']
            commands=[f"M {coordinates(pieces[0]['start'])}"]
            for piece in pieces:
                end=coordinates(piece['end'])
                if piece['kind']=='arc':
                    radius=piece['radius']*size
                    commands.append(f"A {radius:.4f} {radius:.4f} 0 0 {int(piece['sweep']>0)} {end}")
                else:
                    commands.append(f"L {end}")
            parts.append(f'<path d="{" ".join(commands)}" fill="none" stroke="#38bdf8" stroke-width="3"/>')
    else:
        parts.append(f'<polyline points="{points}" fill="none" stroke="#38bdf8" stroke-width="3" opacity="0.8"/>')
    for obj in sim.config['objects']:
        x,y = obj['position']
        label = escape(obj['category'][:1].upper())
        parts.append(f'<circle cx="{x*size+18}" cy="{y*size+18}" r="11" fill="#f59e0b"/><text x="{x*size+18}" y="{y*size+23}" text-anchor="middle" font-size="13">{label}</text>')
    x,y = sim.config['destination']
    parts.append(f'<rect x="{x*size+6}" y="{y*size+6}" width="24" height="24" fill="#22c55e"/>')
    x,y = sim.pos
    parts.append(f'<circle cx="{x*size+18}" cy="{y*size+18}" r="10" fill="#ef4444"/>')
    parts.append('</svg>')
    return '\n'.join(parts)
