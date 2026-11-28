# Reset lock evidence, November 28

Source: local DimOS run `20261128-224709-b7d1`.

- The closure check initially saw a normalized jaw aperture of `0.13261`.
- Lift verification failed with “Jaw feedback did not confirm a sustained hold after lift.” The task was terminal and uncertain.
- Two E-stop sequences logged “operation resume completed” with `succeeded=true`.
- The native state then reported `stopped=false`, `execution=idle`, and no active operation. The separate spatial snapshot still contained an uncertain apple attachment at revision 2. The native payload check continued to reject Reset.
- Fresh jaw feedback was `0.00221`, and the D435i showed the apple on the bench and the headset and strap close to the arm. Recovery motion requires a clear sweep.
