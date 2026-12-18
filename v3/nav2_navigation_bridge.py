"""Historical executable/import path for r2b4_navigation.navigation_bridge."""
if __name__ == "__main__":
    from r2b4_navigation.navigation_bridge import main
    raise SystemExit(main())
else:
    import sys as _sys
    import r2b4_navigation.navigation_bridge as _authority
    _sys.modules[__name__] = _authority
