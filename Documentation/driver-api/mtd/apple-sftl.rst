.. SPDX-License-Identifier: GPL-2.0-only

Apple PPN VFL/SwissPPNFTL
========================

The ``apple-sftl`` driver recovers the logical medium above Apple's PPN flash
mapping. H2FMI supplies complete 16 KiB pages and their 64 metadata bytes
through an aggregate provider. Context reads use the package's separate SLC
address view. The controller serializes each complete transaction.

Supported format
----------------

This implementation supports two measured Hynix PPN profiles, each with two
buses. The 64 GB package has eight CAUs per bus, each with 2,088 blocks of 128
pages, and carries 13G36 (iOS 9.3.5) storage. The 16 GB package has two CAUs
per bus, each with 1,064 blocks of 256 pages, and carries 12H321 (iOS 8.4.1)
storage; its lanes are ordered (bus 0, CAU 0), (bus 1, CAU 0), (bus 0, CAU 1),
(bus 1, CAU 1). Profile selection uses discovered geometry. Other layouts
return ``-EOPNOTSUPP``. The 16 GB profile is read-only: its writer,
reclamation and checkpoint formats are not modelled.

The 16 GB profile seeds the VFL member list from page zero of block 1063 or,
when that bank is erased, block 1062. Its contexts have 1,055 superblocks and
at least 32 range records in multiples of 16. Its summaries are 4 or 8 chunks
and can count their own chunks in the sequence span; replay accounts for
those sequences. On both profiles, padding records map nothing.

Recovery selects four agreeing VFL checkpoint copies and checks each
replicated lane table. A VFL superblock has an 8,192-unit address stride;
units are 4 KiB. Blocks with fewer active lanes have an unused address gap
which the reader rejects.

SFTL subtype-4 context fragments describe the saved logical ranges. Recovery
validates the complete context sequence, then applies later data and trim
records in sequence order. Completed blocks carry summaries at their ends.
Open blocks are scanned completely because an interrupted stripe may leave an
erased lane before another completed lane. Summary allocation spans also
preserve the next sequence floor when it exceeds the last visible record.

The 64 GB map has 15,625,016 entries, including sixteen internal keys. The
block device exposes 15,625,000 entries, or 64,000,000,000 bytes; on the 16 GB
profile 3,906,266 and 3,906,250 entries, or 16,000,000,000 bytes. The disk has
512-byte sector reads and optional read-modify-write sector updates. Linux's disk name
is ``applesftlN``. LwVM and filesystem interpretation happen above this
logical provider. Encrypted partition contents remain ciphertext.

The LwVM partition parser adds a partition to ``applesftlN`` only when its
chunks are stored in order and back to back. iOS often scatters a partition
over the disk. For those, the frontend adds a second, read-only disk,
``applesftlNlwvm``, of the same size: its first page is a copy of the LwVM
header that lists only the scattered partitions, each stored in order from
chunk 1, and every other chunk of it is read through the chunk map from the
main disk or as zeroes. The partition parser then adds them as
``applesftlNlwvmP`` with their LwVM number, PARTUUID and name, so
``root=PARTUUID=`` finds them as it finds any other partition. Partitions
whose map has a hole, a doubled or an out-of-range chunk are reported and
left out. The view has no write path.

Failure and lifetime rules
--------------------------

Malformed context copies and incomplete journal sequences prevent disk
registration. A refresh status is reported as an error. A failed runtime read stops subsequent I/O from this map instance.

H2FMI unregisters the child before releasing its controller state. The block
frontend freezes and drains requests during removal. Its request buffer is
allocated before the disk becomes visible, while blocking requests serialize
access to that buffer and the provider. Request processing uses a NOIO
allocation scope so map and provider buffers cannot trigger recursive
writeback while the queue lock is held.

Append writes
-------------

The aggregate provider must accept a complete 16
KiB page with its 64 metadata bytes, wait for completion, and verify exact
readback before reporting success. The FTL publishes the new mapping after
that success. A short logical write repeats its final 4 KiB entry to fill the
physical program unit; each copy carries its own sequence.

The allocator reserves every saved SFTL context block, all validated VFL
bootstrap member blocks, every block referenced by the recovered map, and the
boot and package tail blocks. It selects a block whose head is erased, then
checks every physical page and metadata byte on every active lane before
programming any page. An occupied candidate is skipped permanently within the
instance. A failed scan stops I/O. Allocation scans have a 500-second limit;
the block queue allows 600 seconds for the scan and synchronous programs.

Data records use native type-1 metadata. Once a block's data region is full,
the driver writes eight summary pages containing native type-1c run entries.
The old Apple checkpoint and the shared map remain intact. Fresh recovery
replays completed data records from an open block, or uses a complete summary.
An interrupted summary can be ignored only when its metadata identifies the
reserved summary tail and the entire preceding data prefix validates in
physical and sequence order. Torn or ambiguous metadata stops recovery.

The recovered allocation floor can exceed the last visible journal record.
This implementation retains its contiguous journal replay rule, so a mismatch
keeps the disk read-only and returns ``-EOPNOTSUPP`` before any program.
Native forward-gap handling requires a separate recovery change with format-
specific fixtures. A map-publication error stops subsequent I/O; a fresh
loader must determine which complete records reached the medium.

Program failures
----------------

A failed data or summary program gives its block up for the session, as
Cascadia's writer does: nothing more is programmed into it and it is not
closed. Every logical page the map still places in that block moves to a new
append block with a fresh sequence, keeping its type and, for relocated user
data, its user epoch; the failed request follows. A failed page that reads
back erased consumed nothing, so its sequences are offered again; one that
reads back exactly as programmed, or torn, keeps its sequences used. A torn
summary page stops the writer. A further failure gives up the new block too;
after eight
failures in one session the writer stops. The VFL is never changed: a really
bad block fails again under iOS, which retires it. Without blank blocks the
request returns ``-ENOSPC`` and the move resumes with the next request.
Relocation during reclamation still stops on any failure.

Torn pages at load
------------------

A program that failed or was cut short, for example by something else
resetting the controller, can leave a torn page: status good but metadata
that is not a record, or erased status over programmed bytes. Recovery
accepts one torn page per open block when it is that block's last programmed
page, and lets the journal miss exactly its four sequences, in the middle or
at the end. Read errors, refresh and unknown statuses still stop recovery, as
does a torn page followed by another programmed page or a torn summary.
Before its first write the writer gives every such block up as above: its
live pages move and the block is never programmed again. As with a failed
program, no checkpoint records the block as awaiting erase.

The block frontend preserves untouched sectors in partial 4 KiB updates and
groups up to four logical pages per program. Every acknowledged write has
completed readback. Flush and FUA use that same completion rule. There is no
erase, discard, checkpoint update, or garbage collection. Allocation returns
``-ENOSPC`` when verified blank blocks run out, and reads remain available.
Writes are only enabled when the provider can program pages and the replayed
journal ends at the allocation floor.

Tests
-----

``tools/testing/kunit/configs/apple_sftl.config`` enables the synthetic medium
tests; a synthetic provider stands in for the controller. The fixtures
generate VFL replicas and lane tables, plus an SFTL checkpoint followed by
completed and open data blocks. Tests cover trim ordering and allocation floors. They also program synthetic pages and load a
fresh map after open and closed blocks, interrupted summaries, and uncertain
programs. Fixtures also cover complete candidate scans, VFL member
reservations, space exhaustion, sequence-floor refusal and the final 48-bit
sequence. Corrupt replicas and sequence gaps must return an error with no disk
or usable map. Test inputs contain no captured device bytes.

The format rules were ported from Orchard's P105 Python reference
(``ftl_map.py``, ``ftl_load.py``, ``ftl_log.py`` and ``ftl_append.py``), which
was checked against native iOS logical reads. A kernel object compile or
synthetic test result does not establish physical-controller timing or qualify
a new device layout.
