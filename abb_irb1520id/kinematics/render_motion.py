"""Render a compact GIF of measured mj_step joint states (8x playback)."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
import sys
import json
from pathlib import Path
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from simulate import Physics


def main():
    output = ROOT/'results/kinematics'
    output.mkdir(parents=True, exist_ok=True)
    rows = np.loadtxt(ROOT/'results/tracking.csv', delimiter=',', skiprows=1)
    sim = Physics()
    renderer = mujoco.Renderer(sim.model, height=480, width=800)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [.58, 0., .72]
    camera.distance = 2.65; camera.azimuth = 135; camera.elevation = -28
    option = mujoco.MjvOption(); option.geomgroup[3] = 0
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 17)
    frames = []
    for index in np.linspace(0, len(rows)-1, 162).astype(int):
        row = rows[index]
        # Rendering recorded states only. Dynamics were integrated by simulate.py.
        sim.data.qpos[sim.qadr] = row[7:13]
        # Hide the independent drop-test probe; its state is not in tracking.csv.
        sim.data.qpos[int(sim.model.joint('probe_free').qposadr[0])+2] = -2
        mujoco.mj_forward(sim.model, sim.data)
        renderer.update_scene(sim.data, camera=camera, scene_option=option)
        frame = Image.fromarray(renderer.render())
        draw = ImageDraw.Draw(frame)
        draw.rectangle((0, 0, 800, 62), fill='#102638')
        draw.text((18, 8), 'ABB IRB 1520ID | Bám đường hàn chữ V | Phát nhanh 8×', font=font, fill='white')
        draw.text((18, 34), f'Thời gian mô phỏng: {row[0]:6.2f} s    Sai số TCP: {row[28]*1000:.5f} mm', font=font, fill='#85d5ed')
        frames.append(frame)
    frames[0].save(output/'abb_welding_simulation.gif', save_all=True, append_images=frames[1:],
                   duration=100, loop=0, optimize=False)
    frames[len(frames)//2].save(output/'simulation_preview.png')
    renderer.close()
    (output/'animation_metadata.json').write_text(json.dumps({
        'source': 'results/tracking.csv: measured states from torque-controlled mj_step',
        'frames': len(frames), 'frame_duration_ms': 100,
        'playback_speed_approx': 8, 'contact_probe': 'hidden; probe state not logged'}, indent=2))
    print(output/'abb_welding_simulation.gif')


if __name__ == '__main__':
    main()
