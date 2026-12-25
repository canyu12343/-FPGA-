"""15 s field protocol with real production scheduling and synthetic 30 Hz fixtures."""
import argparse


def run(series,label,interrupt):
    from test_refit_window import table_native,inputs,exercise,require
    from geometry_v11 import face_native,area_worker
    from geometry_v10 import box_native_v10
    require(table_native.attach() and face_native.attach() and box_native_v10.attach(),"native kernels")
    geom,frames,_=next(inputs(series,label))
    with area_worker.Pool(geom,2) as pool:
        exercise(geom,frames,interrupt,pool)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    p.add_argument("--interrupt",action="store_true")
    a=p.parse_args()
    run(a.series,a.label,a.interrupt)
