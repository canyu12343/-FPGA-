"""Fetch exactly the archived development burst corresponding to a loaded card.

The ordinal and image hash select a previously approved burst. No labels,
paths, review outcomes or alternative pictures are handed to the operator
solver. Off-line mode never contacts the board.
"""
import zlib
import ground_history
import studio_archive as station
import studio_history as archive
from dev_pixels import require
from field_receipts import local,session


class Catalog(ground_history.Catalog):
    def selected(self,i):
        meta,payload=self.entry(i)
        require(payload and meta.get("origin")=="development" and meta["sample"]["index"]==i
                and not meta["live"],"guide_archive")
        wire,cam,maps,pair=station.station()
        require(cam==meta["cam"] and wire.epoch==97,"profile_change")
        prefix=meta["sample"]["ref"]
        require(len(prefix)==7,"guide_archive")
        for name in (station.EARLY,station.SESSION):
            for branch in ("empty_ref","dev_tune"):
                root=local(session(name)/branch)
                for path in sorted(root.iterdir()):
                    if not path.is_dir():continue
                    group=local(path)
                    require(group==group.resolve() and group.parent==root,"guide_archive")
                    # Only hash the short identifying metadata while searching.
                    # The selected burst still passes all image, Q6, station and
                    # motion checks. Ambiguous prefixes cannot bypass equality
                    # with the complete endpoint payload and burst digest.
                    manifest=local(group/"meta.json")
                    if not station.sha(manifest).startswith(prefix):continue
                    m=station.get(manifest)
                    if m["quality"]["strict_still"] is not True:continue
                    m,key=station.verify(group)
                    if key[:7]!=prefix or station.excluded_empty(group,m,key):continue
                    require(m["native"] and m["camera"]==cam and m["expected_pair_sha256"]==pair
                        and len(m["exposures"])==8 and all(a["frame"]["cal"]==wire.calib_id and
                        a["frame"]["epoch"]==wire.epoch for a in m["exposures"]),"profile_change")
                    frames=list(station.recover(group,m,maps))
                    require(len(frames)==8 and frames[-1].tobytes()==payload
                        and zlib.crc32(payload)==meta["sensor_crc"]
                        and archive.data_hash(frames)[:12]==meta["sensor_digest"],"guide_checksum")
                    return frames,dict(cam)
        raise ValueError("guide_archive")
