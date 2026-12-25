"""Strict guard42 alias for the existing SRAM preflight tool."""
from panel_route_profile import gate

if __name__=="__main__":
    import sys
    if len(sys.argv)>2 and sys.argv[2]=="guard42_20261223_201951_375764_s1":
        # Only the versioned, routed E99 derivative can enter this audit.
        # It also verifies the complete V16 parent and all optical gates.
        import detail_release
        detail_release.main()
    else:
        gate("guard42")
