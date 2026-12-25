"""Parts of a lap in the track simulator: the real node, drawn pictures, a model of the motors."""
import pytest

from track_sim import World, drive_lap, motors


@pytest.mark.parametrize('rover', ['as measured', 'weak battery', 'slow reports'])
def test_stops_inside_the_braking_zone(rover):
    notes, _ = drive_lap(World(), seconds=22, seed=1, rover=motors.ROVERS[rover], until=lambda lap: lap.pose[0] > 1.6)
    seconds, inside = notes['brake_at']
    assert 0.05 < inside < 0.31          # the axle, in the 36 cm long zone
    assert notes['brake_stop_s'] >= 1.0 and seconds < 12.0 and notes['line'] == []
