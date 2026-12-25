import json
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest
import yaml

from rover_contest.checkpoint_course import CheckpointConfig
from rover_contest.traffic_light import LightConfig, find_green_light

CFG = LightConfig()
# Glow colours as OpenCV HSV. Green was measured on saved frames of the real light;
# red and yellow are typical LED values, not measured.
GREEN, YELLOW, RED = (79, 235, 160), (27, 235, 200), (2, 235, 200)


def start_line(lamp=None, at=(134, 232), radius=6, size=(640, 480)):
    """Blue wall, bright daylight window, turquoise start floor and optionally a lit lamp."""
    hsv = np.full((480, 640, 3), (104, 220, 140), np.uint8)
    hsv[60:140, 100:220] = (92, 110, 255)
    hsv[256:] = (84, 160, 130)
    if lamp is not None:
        cv.circle(hsv, at, radius, lamp, -1)
        if radius < 20:
            cv.circle(hsv, at, 1, (0, 0, 255), -1)  # overexposed white centre
    return cv.resize(cv.cvtColor(hsv, cv.COLOR_HSV2BGR), size, interpolation=cv.INTER_NEAREST)


@pytest.mark.parametrize('color', ['red', 'green'])
def test_real_lamp(color):
    # 50x50 crops of raw camera frames from the run of 2026-12-25, robot at the start line.
    image = start_line()
    image[205:255, 54:104] = cv.imread(str(Path(__file__).parent / 'data' / f'light_{color}.png'))
    assert find_green_light(image, CFG).green == (color == 'green')


def test_green_lamp_is_found_across_the_region():
    for x in (72, 134, 300):
        found = find_green_light(start_line(GREEN, at=(x, 232)), CFG)
        assert found.green
        assert abs(found.blob[0] - x) <= 1 and abs(found.blob[1] - 232) <= 1
        json.dumps(found.blob)  # goes into /lane/status


@pytest.mark.parametrize('lamp', [None, RED, YELLOW])
def test_red_yellow_and_dark_light_are_not_green(lamp):
    assert not find_green_light(start_line(lamp), CFG).green


def test_blob_must_have_lamp_size_and_position():
    assert find_green_light(start_line(GREEN, radius=2), CFG).state == 'too_small'
    assert find_green_light(start_line(GREEN, radius=25, at=(134, 200)), CFG).state == 'too_big'
    assert find_green_light(start_line(GREEN, at=(134, 40)), CFG).state == 'outside_region'
    assert find_green_light(start_line(GREEN, at=(500, 232)), CFG).state == 'outside_region'


def test_large_green_object_is_not_cropped_to_lamp_size():
    # Only the lower edge of this object is inside the region.
    image = start_line(GREEN, at=(270, 132), radius=40)
    assert not find_green_light(image, CFG).green


def test_turquoise_start_floor_is_not_green():
    hsv = np.full((480, 640, 3), (104, 220, 140), np.uint8)
    hsv[250:] = (80, 200, 150)  # floor in the lamp's own colour
    assert not find_green_light(cv.cvtColor(hsv, cv.COLOR_HSV2BGR), CFG).green


def test_settings_are_scaled_to_the_image_size():
    image = start_line(GREEN, size=(1280, 960))
    found = find_green_light(image, CFG)
    assert found.green
    assert abs(found.blob[0] - 134) <= 1


def test_invalid_settings_are_rejected():
    with pytest.raises(ValueError):
        LightConfig(light_y_min=300, light_y_max=200)
    with pytest.raises(ValueError):
        LightConfig(light_blob_min_px=900)


def test_config_file_matches_parameter_names_and_types():
    path = Path(__file__).parents[1] / 'config' / 'checkpoints.yaml'
    params = yaml.safe_load(path.read_text(encoding='utf-8'))['lane_follower']['ros__parameters']
    defaults = {**vars(CheckpointConfig()), **vars(LightConfig())}
    assert set(params) == set(defaults)
    # ROS refuses to start the node when a value's type differs from the default's.
    assert {k: type(v) for k, v in params.items()} == {k: type(v) for k, v in defaults.items()}
