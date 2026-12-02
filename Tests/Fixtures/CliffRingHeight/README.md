# Cliff ring height feedback

`4001577844-crop.txt` preserves the 14 by 14 neighborhood of the original
`MapGenerator/Release/Maps/20261202-203649/0008-seed-4001577844.yrm`, in
native map coordinates. The six complete cliff pieces around (194,147) form
a closed datum-2 ring. Cliff32 subframe 3 at (194,147) is level 6, but its
east, south and southeast exposed neighbors are level 2. The source rendered
image shows a black gap below this corner. The crop intentionally omits the
rest of the map, so unrelated incomplete-image errors are expected.

`MapGenerator/Tools/test_cliff_ring_height.py` runs the production checker on
this frozen crop and controls for an upper level-6 plane, an ordinary slope,
and an opened cliff ring. It asserts the height issue specifically, not that
the cropped state passes the complete map audit.

Source SHA-256: `C5F1B266165833836B0CD068EB74429AFE3B62D9D7D268037C8F371FC8DD2C7E`.
