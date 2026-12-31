# ONE UP storage checks

The CM5 laptop uses a 500 GB Netac drive on PCIe Gen 2. A controller timeout during initial USB installation and block errors during a later awake session led to this optional queue-size trial. Both happened before this change. Neither incident identifies a particular defective component.

## Selecting a queue size

An ordinary build keeps 64 entries in each I/O ring and admits up to 32 regular commands. To test a smaller queue, export `PECTIN_NVME_QD=16` for the kernel build and any subsequent kernel pack step. This puts `pectin_nvme_qd=16` in the XNU arguments in that image. Firmware selection of the root disk stays in the original `cmdline.txt`. A build with no override or an explicit value of 64 uses the usual size. The builder rejects unsupported choices and duplicate arguments.

In the 16-entry configuration the drive can have up to 14 regular commands pending. One ring entry stays empty and one is available for a polled operation. The admin queue, cache policy, host memory target, link speed and voltage settings stay unchanged. Startup and reset use identical submission and completion queue sizes. The normal command identifier still has five slot bits. The polled interface uses the high bit for separate identifiers and shares the normal completion processing when interrupts are enabled.

A controller that explicitly rejects host memory can continue without it. If the driver cannot tell whether the controller accepted the host memory, startup stops. It fences DMA and keeps the allocation until the controller acknowledges the disable. The runtime watchdog still reaps late completions before reset, retries outstanding requests at most once and takes the disk offline on failed recovery.

## Testing without a host memory buffer

Set `PECTIN_NVME_HMB_MB=0` for both build and pack to include `pectin_nvme_hmb_mb=0`. The driver then skips the optional NVMe Host Memory Buffer (HMB) offer. An unset variable keeps the original driver policy. Only zero is accepted as an override. Check the preferred and allocated page counts in the registry. A controller can request 16384 pages yet receive zero. This change leaves the controller's write cache, flush behavior, queue depth and link speed alone. Compare resets and errors over repeated boots and matched amounts of I/O. A short error-free run does not establish a cause.

## Reading the result

Run the following on the ONE UP. The output excludes device serial numbers.

```sh
ioreg -r -w0 -l -d1 -c IONVMeController | grep -E 'PectinNVMe|PCIeLinkGen|HMBAllocatedPages|PectinCompletionInterrupts'
ioreg -r -w0 -l -d1 -c IOBlockStorageDriver | grep Statistics
```

`PectinNVMeQueueDepth` reports the number of I/O queue entries. `PectinNVMeRecovery` is zero until the first controller reset. It records the count and most recent event. The status fields are snapshots.

| Bits | Meaning |
| --- | --- |
| 63–32 | Reset count for this boot |
| 31–28 | Low four bits of the initiating admin opcode, when applicable |
| 27–24 | Cause, 0 for I/O deadline, 1 for fatal status, 2 for admin tag mismatch, 3 for admin timeout |
| 23–20 | Reset admin result, 0 for no error, 1 for rejection, 2 for do-not-retry, 3 for tag mismatch, 4 for timeout |
| 19–16 | Stage, 0 for restored, 1 for disable, 2 for enable, 3 for queue request, 4 for completion queue, 5 for submission queue, 6 for returning host memory |
| 15–8 | Low byte of controller status at the last ready check |
| 7–0 | Low byte of PCIe root port status before recovery. Bits 4 and 5 indicate PHY and link |

The interrupt snapshot updates during SMART sampling. It can stay constant while storage is working. Compare the block driver's operation, byte and error counts as well. If the error counts climb and the byte counts stay fixed, stop new workloads. Keep the existing boot files intact and check storage before further testing. A successful wake or filesystem check cannot prove the SSD will remain reliable.

`PectinNVMeTimeout` is published with each recovery. It captures the last pre-reset deadline check, after a final completion poll. A zero value means there was no expired ordinary command at that check. `PectinNVMESMARTMicros` records the duration of a successful health refresh already requested by macOS, in microseconds. Neither property issues extra commands. The properties are published separately, so sample again after a reset.

| Bits | Timeout snapshot |
| --- | --- |
| 31–0 | Other successful read and write commands since the oldest attempt, modulo 2³² |
| 39–32 | Issued commands still awaiting completion, including that attempt |
| 47–40 | Oldest operation, 0 flush, 1 write, 2 read, 9 dataset management |
| 48 | Oldest command was already retried |
| 49 | An unmatched ordinary completion has been seen since boot |
| 50 | A direct polled operation skipped a different completion since boot |
| 62–51 | Time past deadline in 10 ms units, capped at 4095 |

## Host regression checks

Run `bash tests/drivers/run_nvme_tests.sh <kernel object directory>` after building the kernel. The independent model derives the I/O ring size from both Create Queue commands at every startup and reset. It runs both depths through concurrent and delayed I/O, lost interrupts, recovery stages, host memory outcomes, polled completions and shutdown. Tests use synthetic data.
