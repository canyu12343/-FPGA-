"""Frozen optical comparison, procedural cross-fitting. Never write control grids."""
import hashlib
from pathlib import Path
import zlib
from dev_pixels import RESULTS,require,get,sha
import row_shield as shield
from row_shield import base,checker
import calibration_pack_v9 as transport


ORIGIN="anchor_grid_20261223_141807_607349.json"
PROOF="0613e5c0ceb90b0801a02f7fa6e0f93397d8e9c6aa9b5f050247c609d5296470"
METHOD="lens"
ROUTES=("stock","cross0","cross1")


def frozen():
    receipt=RESULTS/ORIGIN
    require(sha(receipt)==PROOF,"cross checks")
    doc=get(receipt)
    require(doc["versions"]==shield.signature() and doc["fit"]==checker.DIGEST and
        doc["development"] and not doc["adjusted_firmware"] and doc["origin"]==base.SEAL,"version")
    grid,rows=base.previous()
    _,poses,_=checker.load()
    result={"stock":grid}
    for held in (0,1):
        entry=doc["packages"][held]
        compare=shield.maps(grid,rows,poses,held)
        require(entry["session"]==held and all(hashlib.sha256(v).hexdigest()==entry["grid"][k]["sha"]
                for k,v in compare.items()),"optical drift")
        result[ROUTES[held+1]]=compare[METHOD]
    require(len(set(result.values()))==3 and zlib.crc32(grid)==0x89bd83fb,"grid revisions")
    return result


def packets(grid):
    chunks=list(transport.grid_datagrams(grid,98))
    require([len(p) for p in chunks]==[1034]*9+[962],"load packets")
    return b"".join(chunks)


def signature():
    return dict(cross=PROOF,row_maps=sha(Path(__file__)),grid_engine=shield.signature(),
                serializer=sha(Path(transport.__file__)))


if __name__=="__main__":
    for name,grid in frozen().items():
        print(name,"%08x"%zlib.crc32(grid),hashlib.sha256(grid).hexdigest(),len(packets(grid)))
