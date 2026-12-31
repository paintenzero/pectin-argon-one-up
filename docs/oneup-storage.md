# ONE UP storage checks

The CM5 laptop uses a 500 GB Netac drive on PCIe Gen 2. A controller timeout during initial USB installation and block errors during a later awake session led to this optional queue-size trial. Both happened before this change. Neither incident identifies a particular defective component.

## Trial build on the ONE UP

Set the same environment variables for the kernel build and the final pack step. The v20 trial profile is

```sh
export PECTIN_NVME_QD=16 PECTIN_NVME_HMB_MB=0
export PECTIN_NVME_CQE=1 PECTIN_NVME_SLOTS=4 PECTIN_NVME_RESET=1
```

These choices combine the existing 16-entry rings and disabled host memory with additional completion checks, a four-command limit and a different recovery sequence. They do not change the root disk selector, controller firmware, link speed or power settings. Omit the variables for the upstream behavior. The builder rejects duplicate kernel arguments and unsupported values.

A read timeout on v19 recovered with 15,679 newer completions and only one command left. A later boot stalled on a write with all 14 ordinary slots pending. Its disable wait ended with Ready still set. The monitor recorded failed reads and writes with unchanged byte counts. These observations motivated separate checks for inconsistent completions and controller recovery. They do not identify the failed component.

## Selecting a queue size

An ordinary build keeps 64 entries in each I/O ring and admits up to 32 regular commands. To test a smaller queue, export `PECTIN_NVME_QD=16` for the kernel build and any subsequent kernel pack step. This puts `pectin_nvme_qd=16` in the XNU arguments in that image. Firmware selection of the root disk stays in the original `cmdline.txt`. A build with no override or an explicit value of 64 uses the usual size. The builder rejects unsupported choices and duplicate arguments.

In the 16-entry configuration the drive can have up to 14 regular commands pending. One ring entry stays empty and one is available for a polled operation. The admin queue, cache policy, host memory target, link speed and voltage settings stay unchanged. Startup and reset use identical submission and completion queue sizes. The normal command identifier still has five slot bits. The polled interface uses the high bit for separate identifiers and shares the normal completion processing when interrupts are enabled.

A controller that explicitly rejects host memory can continue without it. If the driver cannot tell whether the controller accepted the host memory, startup stops. It fences DMA and keeps the allocation until the controller acknowledges the disable. The runtime watchdog still reaps late completions before reset, retries outstanding requests at most once and takes the disk offline on failed recovery.

## Limiting ordinary commands

The optional XNU argument `pectin_nvme_slots=4` limits the driver to four regular commands at once. Set `pectin_nvme_qd=16` separately to retain the 16-entry hardware rings. A large transfer can use three regular slots so a different request can still start. The polled path retains its separate reservation. Command IDs, DMA buffers, write cache, flush behavior, retry limits and controller reset timing are unchanged. The limit persists through a controller reset.

Check `PectinNVMeSlots` for the effective admission limit and `PectinNVMeQueueDepth` for the ring size. With no override the driver admits 14 regular commands on a 16-entry ring or 32 on a 64-entry ring. The four-command setting is an experiment for a drive that stalled with all 14 regular slots in use. It can reduce throughput. A successful boot cannot establish that the controller will remain responsive.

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

### Optional completion sampling

The XNU argument `pectin_nvme_cqe=1` enables an additional check for ordinary I/O. It is off by default. The driver reads the final 32-bit completion word, which contains the command ID, phase and status together. After seeing the expected phase it orders the loads and samples again. If the words disagree it takes one more sample. Only a matching consecutive pair with the expected phase can advance. The submission queue ID and head must also be valid. The existing active-slot and full-ID checks still decide which request, if any, can complete.

A changing word or invalid queue field leaves the entry for a later poll. The watchdog checks the queue again before recovery. Repeated observations of one entry can therefore count as multiple mismatches. A stable wrong ID follows the existing unmatched completion path. Admin commands, panic polling and a running interrupt-enabled polled transfer keep their existing consumers.

Before starting a new interrupt-enabled polled transfer with an entry deferred, the driver checks that head again. If it is still unsettled, the poller returns an error before posting a command and releases the watchdog lock. This prevents a switch to an unchecked consumer for a previously rejected entry.

`PectinNVMeCQESamples` updates at registration, SMART refresh and recovery. Bit 0 indicates whether the option is enabled. Bits 1–31 count disagreements between the first two samples. Bits 32–63 count the subset where the last two samples failed to agree with the expected phase. An unchanged count does not rule out a lost completion or two identical stale observations.

### Completion history during an expired attempt

`PectinNVMeCQE` is sampled at the same deadline check and published before the recovery counter changes. Its scope is one attempt of the oldest expired request. A value of zero means that no mismatch was observed during that attempt or there was no expired request. The older sticky bit 49 of `PectinNVMeTimeout` can still be set by an earlier incident. A retry or a reused slot starts with empty history.

| Bits | Most recent unexpected completion while that attempt was pending |
| --- | --- |
| 23–0 | Successful data completions since that attempt started, measured at the mismatch, modulo 2²⁴ |
| 31–24 | Number of mismatches during the attempt, saturated at 255 |
| 46–32 | Completion status without its phase bit |
| 47 | Submission queue ID differs from the I/O queue |
| 48 | Submission head outside the advertised ring |
| 49, 50 | All-zero or all-one command ID, respectively |
| 51 | Poller bit set |
| 52 | Zero generation in normal tag layout |
| 53 | Slot outside the regular command set |
| 54 | Slot named by the low five bits currently issued |
| 55 | Nonzero ID equals a retained tag on a slot that has completed |
| 56, 57 | ID or status changed on reread before returning the entry to the controller |
| 58, 59 | Same low five bits or same upper eleven bits as the expired request, respectively |
| 60 | ID differs from the expired request's tag in exactly one bit |
| 61 | Reread ID equals the expired request's tag |

This comparison never completes an unmatched request. The original slot and full-tag check still decides which completion belongs to which request. A mismatch can occur while multiple commands are outstanding. Even a tag differing by only one bit cannot prove which command the controller intended to complete. These fields contain no command IDs, addresses or data.

## Host regression checks

Run `bash tests/drivers/run_nvme_tests.sh <kernel object directory>` after building the kernel. The independent model derives the I/O ring size from both Create Queue commands at every startup and reset. It runs both depths through concurrent and delayed I/O, lost interrupts, recovery stages, host memory outcomes, polled completions and shutdown. Tests use synthetic data.

## PCIe1 root-port observations

The firmware may pass an already trained SSD link to Pectin. A cold link follows a separate start sequence. To compare the two, the NVMe driver takes read-only samples of the [BCM2712 AXI controls](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/pci/controller/pcie-brcmstb.c#L1008-L1035), the [local root port](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/pci/controller/pcie-brcmstb.c#L845-L862) and [PCI Express status registers](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/include/uapi/linux/pci_regs.h#L720-L757). Sampling leaves controller settings and error flags unchanged. It performs no extra endpoint configuration or NVMe commands.

`PectinNVMeBridge` packs two samples into one 64-bit value. The low word is the firmware handoff. The high word is the state after link setup and before opening the drive. Bit 63 also records whether Pectin ran the full link start. For each 32-bit sample use these fields.

| Bits | Meaning |
| --- | --- |
| 23–16 | Low byte of PCIe status, including PHY, link and root mode |
| 15 | Valid AXI and VDM sample. Ignore the lower bits if zero |
| 14 | VDM QoS control enable from MISC_CTRL_1 bit 5 |
| 13–0 | Low 14 bits of AXI_INTF_CTRL. Bits 13–11 select QoS fixes, bit 7 enables request FIFO propagation, bits 5–0 set the outstanding request limit |

Pectin's existing cold setup requests all three QoS fixes and clears bits 7 and 14 of the sample. If bit 12 reads back as zero, that path requests an outstanding limit of 15. Some bits can be reserved. A discrepancy alone does not establish a fault.

`PectinNVMePortBoot` and `PectinNVMeAERBoot` are the root-port status before opening the drive. `PectinNVMePortAtReset` and `PectinNVMeAERAtReset` sample the same fields just before the most recent watchdog reset. They appear on recovery after provider registration. Read them with `PectinNVMeRecovery` after publication finishes. A missing value or 64 one-bits indicates unavailable data.

| Property | High 32 bits | Low 32 bits |
| --- | --- | --- |
| Port | Device Status, then Device Control (16 bits each) | Link Status, then Link Control (16 bits each) |
| AER | Uncorrectable Error Status | Correctable Error Status |

The driver checks at most eight local extended capability headers for Advanced Error Reporting (AER). Compare newly set bits with boot and earlier samples. Error bits can persist, and controller masks or unsupported reporting may hide an event. An unchanged reading cannot rule out a drive or link fault.

## Controller disable timing

`PectinNVMeReadyLimitMS` is the configured wait per Ready transition in milliseconds, derived from CAP.TO at startup. The default for an unspecified timeout is 5000 ms. This is separate from the 25-second I/O deadline. A reset can take both waits plus the time for admin commands.

`PectinNVMeDisable` is published with the most recent watchdog recovery, before its counter changes. It records only the disable wait, even if a later step failed. The driver reuses the CSTS reads and PCI Command readback already in the recovery path. The only extra register read is local to the root port.

| Bits | Meaning |
| --- | --- |
| 7–0 | First CSTS low byte after writing CC to disable |
| 15–8 | Last CSTS low byte in the same wait |
| 23–16 | Bitwise OR of all CSTS low bytes in the wait |
| 31–24 | Root-port PCIe status low byte at the end of the wait |
| 47–32 | Elapsed 10 ms units, rounded down, capped at 65535 |
| 63–48 | PCI Command after disabling bus mastering on failed recovery. Ignore on success |

A first, last and OR value of 1 shows that RDY remained set in every sample and no other low status bit appeared. It cannot establish whether the controller accepted the CC write. A returned PCI Command of 0xffff may mean the device was inaccessible. Otherwise inspect bit 2 to check whether bus mastering still appeared enabled.

## Optional watchdog reset mode

`pectin_nvme_reset=1` selects `PectinNVMeResetMode=1`. Every other value leaves the original reset path selected. This mode applies only to recovery of a previously running controller. It retains the submission and completion entry sizes in CC when clearing EN, and sleeps between CSTS polls for up to 1 ms. The final fraction of a millisecond uses a bounded delay. Each Ready transition retains its elapsed-time limit. As on the standard path, the driver makes one last check on waking. The scheduler may deliver that wake late.

The [Raspberry Pi Linux driver](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/nvme/host/core.c#L2303-L2350) likewise preserves the other configuration fields and sleeps between status reads. This is a recovery experiment. It does not prevent the original timeout or change link settings, queue allocation, the first controller initialization, shutdown or the bus-master fence on failure. The synthetic controller in the test only accepts a disable that preserves entry sizes. Its behavior is a test case and has not been established for the physical SSD.
