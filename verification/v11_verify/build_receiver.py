"""Build the optional Win64 UDP readers in a local, content-addressed directory."""
from dev_pixels import ROOT
from geometry_v11.queued_reader import build
if __name__=="__main__":
    for mode in ("wide","iocp"):print(build(mode))
