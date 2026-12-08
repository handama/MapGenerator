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

`3220984450-crop.txt` preserves the native 21 by 21 neighborhood of
`20261204-183112/0015-seed-3220984450.yrm`. At (221,115), the high
corner is level 6 while its east neighbor is level 2 with ordinary slope 8.
That slope's west-edge vertices are both level 2, so it cannot back the
corner. The contour meets other native terrain rather than forming a pure
closed cliff loop. The regression also changes that neighbor to level 5
with slope 3 (both shared-edge vertices reach 6), and slope 1 (only the
opposite edge reaches 6). Unrelated incomplete images at the crop boundary
are expected.

`3042557307-front-corners.txt` retains two 15 by 15 crops of the
exported ReplayV3 map, centered on (186,72) and (137,213). Each tile is
a complete Cliff09 front turn with an unsupported upper vertex. The
connected cliffs form two separate 12- and 14-image loops. The checker
must report both corners, accept a slope that supplies the shared upper
vertex, and clear the two disconnected rims to their original level 2.
