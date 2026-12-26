import numpy as np
import pytest

from rc_tracking.homography import (
    CalibrationError, calibrate, contact_pixel, load_calibration, read_points_csv,
    save_calibration, to_map)

# A plausible oblique camera: image pixels -> metres on the floor.
H_TRUE = np.array([[0.004, 0.0005, -2.0], [0.0002, -0.008, 5.0], [0.00001, 0.0006, 1.0]])
FIT = [(100, 150), (640, 140), (1180, 150), (100, 650), (640, 660), (1180, 650), (640, 400)]
CHECK = [(300, 300), (900, 300), (640, 550)]


def project(uv):
    p = H_TRUE @ np.array([uv[0], uv[1], 1.0])
    return p[:2] / p[2]


def rows(fit=FIT, check=CHECK, check_shift=0.0):
    out = [(f'f{i}', *uv, *project(uv), 'fit') for i, uv in enumerate(fit)]
    out += [(f'c{i}', *uv, *(project(uv) + [check_shift, 0]), 'check')
            for i, uv in enumerate(check)]
    return out


def calib(data, **kw):
    return calibrate(data, map_name='room', camera_id='cam', width=1280, height=720, **kw)


def test_recovers_map_position():
    c = calib(rows())
    assert to_map(c, 500, 420) == pytest.approx(tuple(project((500, 420))), abs=1e-3)
    assert c['check_max_error_m'] < 1e-3


def test_outside_calibrated_polygon_is_none():
    assert to_map(calib(rows()), 20, 20) is None


def test_rejects_collinear_points():
    with pytest.raises(CalibrationError, match='일직선|좁'):
        calib(rows(fit=[(100 + 150 * i, 200 + 50 * i) for i in range(7)]))


def test_rejects_narrow_coverage():
    with pytest.raises(CalibrationError, match='좁'):
        calib(rows(fit=[(600 + 10 * (i % 3), 300 + 10 * (i // 3)) for i in range(7)]))


def test_rejects_large_check_error():
    with pytest.raises(CalibrationError, match='검증'):
        calib(rows(check_shift=0.5))


def test_rejects_too_few_points():
    with pytest.raises(CalibrationError):
        calib(rows(fit=FIT[:5]))
    with pytest.raises(CalibrationError):
        calib(rows(check=CHECK[:2]))


def test_rejects_too_many_outliers():
    data = rows()
    for i in (0, 2, 4):
        r = list(data[i])
        r[3] += 1.0 + i
        data[i] = tuple(r)
    with pytest.raises(CalibrationError):
        calib(data)


def test_save_and_load_checks_identity(tmp_path):
    path = tmp_path / 'c.yaml'
    save_calibration(path, calib(rows()))
    c = load_calibration(path, map_name='room', camera_id='cam')
    assert to_map(c, 640, 400) == pytest.approx(tuple(project((640, 400))), abs=1e-3)
    with pytest.raises(CalibrationError, match='지도'):
        load_calibration(path, map_name='other', camera_id='cam')
    with pytest.raises(CalibrationError, match='카메라'):
        load_calibration(path, map_name='room', camera_id='x')
    with pytest.raises(CalibrationError):
        load_calibration(tmp_path / 'missing.yaml', map_name='room', camera_id='cam')


def test_load_rejects_corrupt_matrix(tmp_path):
    c = calib(rows())
    c['H'] = [[0, 0, 0]] * 3
    save_calibration(tmp_path / 'c.yaml', c)
    with pytest.raises(CalibrationError):
        load_calibration(tmp_path / 'c.yaml', map_name='room', camera_id='cam')


def test_csv_header_and_values(tmp_path):
    p = tmp_path / 'p.csv'
    p.write_text('id,u_px,v_px,x_m,y_m,split\na,1,2,3.5,4,fit\n')
    assert read_points_csv(p) == [('a', 1.0, 2.0, 3.5, 4.0, 'fit')]
    p.write_text('id,u,v\n')
    with pytest.raises(CalibrationError):
        read_points_csv(p)
    p.write_text('id,u_px,v_px,x_m,y_m,split\na,1,2,nan,4,fit\n')
    with pytest.raises(CalibrationError):
        read_points_csv(p)


def test_contact_pixel_and_truncation():
    assert contact_pixel((100, 50, 200, 150), 1280, 720) == (150, 150)
    assert contact_pixel((100, 50, 200, 150), 1280, 720, 'center') == (150, 100)
    assert contact_pixel((0, 50, 200, 150), 1280, 720) is None
    assert contact_pixel((100, 600, 200, 720), 1280, 720) is None
