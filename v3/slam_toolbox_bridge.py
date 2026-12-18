"""Historical executable/import path for the independent SLAM bridge."""
if __name__ == "__main__":
    from r2b4_hardware.slam_toolbox_bridge import main
    raise SystemExit(main())
else:
    import sys as _sys
    import r2b4_hardware.slam_toolbox_bridge as _authority
    _sys.modules[__name__] = _authority
