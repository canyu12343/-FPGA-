"""Build only the optional fixed-geometry kernels. Never connects to hardware."""
from dev_pixels import ROOT
from geometry_v11.optics import native

if __name__ == "__main__":
    print(native.SO.name, native.build())
