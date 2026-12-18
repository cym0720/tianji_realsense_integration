"""Configure a RealSense sensor for independent continuous acquisition."""


def configure_free_run(device, rs) -> None:
    """Disable inter-camera synchronization on sensors that expose the option."""
    for sensor in device.query_sensors():
        if sensor.supports(rs.option.inter_cam_sync_mode):
            sensor.set_option(rs.option.inter_cam_sync_mode, 0)
