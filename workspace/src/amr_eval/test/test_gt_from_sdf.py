from amr_eval.gt_from_sdf import rasterize, shapes_from_sdf
from amr_eval.map_io import OCCUPIED


def test_gt_from_sdf(tmp_path):
    sdf = tmp_path / 'w.sdf'
    sdf.write_text('''<sdf version="1.8"><world name="w">
      <model name="wall"><static>true</static><pose>1 0 0.5 0 0 0</pose><link name="l">
        <collision name="c"><geometry><box><size>0.1 2 1</size></box></geometry></collision></link></model>
      <model name="mark"><static>true</static><pose>0 0 0.001 0 0 0</pose><link name="l">
        <visual name="v"><geometry><box><size>1 1 0.002</size></box></geometry></visual></link></model>
      <model name="low"><static>true</static><pose>-1 0 0.05 0 0 0</pose><link name="l">
        <collision name="c"><geometry><box><size>0.2 0.2 0.1</size></box></geometry></collision></link></model>
    </world></sdf>''')
    shapes = shapes_from_sdf(str(sdf), 0.17)
    assert len(shapes) == 1          # 바닥 표시(충돌 없음)와 낮은 상자(0.1 m)는 제외
    m = rasterize(shapes, 0.05)
    assert m.world_to_cell(1.0, 0.0) is not None
    r, c = m.world_to_cell(1.0, 0.0)
    assert m.grid[r, c] == OCCUPIED
