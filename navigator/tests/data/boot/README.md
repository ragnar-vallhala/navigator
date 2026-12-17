# Boot vectors

Copied unchanged from NavHAL `tests/vectors/boot/` (NavHAL main, PR 148). They
are the reference for the loader protocol 2 frames and the signed-image header,
so Navigator and the NavHAL host library check the same bytes. The signing key
is a throwaway; its private half is not in either repository.

To refresh, copy the files again from NavHAL and run `tst_boot_vectors`. A
failure there means the two sides have drifted: fix the side that is wrong, do
not edit the vectors here.
