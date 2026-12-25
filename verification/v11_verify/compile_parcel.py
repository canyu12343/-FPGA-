"""Compile locally. No receiver is started."""
from dev_pixels import Path
from geometry_v11 import parcel_native
import os
if __name__=="__main__":
    if os.environ.get("PG200_MINGW"):
        parcel_native.COMPILER=Path(os.environ["PG200_MINGW"])/"g++.exe"
    parcel_native.build()
