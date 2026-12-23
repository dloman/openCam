# Lawyer review checklist (before the first public release)

Prepared for the founder's legal counsel (task LIC1, decision 0002). This is a list of
questions, not legal advice. Every answer, and who gave it, should be recorded here or in a
follow-up decision record in `docs/decisions/`.

Background: the project is a CNC CAM engine (C++ engine, later a desktop UI and possibly a hosted
service). It is licensed AGPL-3.0-or-later as a pure AGPL project: no CLA, no proprietary dual
license, contributions under the project license (no DCO sign-off since 2026-12-22). Revenue is planned from support, services, and hosting.

## 1. License choice

- [ ] Is AGPL-3.0-or-later (rather than AGPL-3.0-only) the right choice? "Or later" lets the
      FSF's future versions apply. Do we accept that?
- [ ] Without a CLA, the project can never relicense, offer a commercial license, or move off
      the AGPL without every contributor's consent. Confirm the founder accepts this for good.
- [ ] The founder dropped DCO sign-off (2026-12-22): contributors only confirm, by opening a
      pull request, that they may submit the work (CONTRIBUTING.md). Is that enough provenance
      assurance? Do contributions made in employees' work time need employer
      disclaimers? (The AGPL text's "How to Apply" section mentions this.)
- [ ] Copyright line: is "Copyright (C) 2026 The cam contributors" acceptable, or should files
      name a legal entity or individual authors? Is a project name or trademark needed first?
- [ ] Is the founder's employer (if any) a party to the IP? Check whether an employment IP
      assignment or moonlighting clause applies to work on this project.
- [ ] LICENSE is the unmodified text from https://www.gnu.org/licenses/agpl-3.0.txt (CI checks
      its SHA-256). Confirm that no extra preamble or additional permissions (AGPL section 7)
      are wanted.

## 2. Compatibility list (`tools/deps_registry/registry.yaml`)

- [ ] Review `approved_licenses`. Points to confirm in particular:
  - GPL-3.0 code combined with AGPL-3.0 under section 13 of each license.
  - GPL-2.0-or-later code used under GPL-3.0.
  - LGPL-2.1 and LGPL-3.0 libraries, linked statically or dynamically. What re-linking or
    object-file obligations apply to distributed binaries?
  - `LGPL-2.1-with-OCCT-exception` (Open CASCADE). Check the exception's actual wording.
  - MPL-2.0 is allowed only without the "Incompatible With Secondary Licenses" notice.
  - Apache-2.0 works with GPL-3.0 and AGPL-3.0, but not with GPL-2.0. Check its NOTICE-file and
    patent-termination obligations.
  - BSD-2-Clause, BSD-3-Clause, MIT, BSL-1.0, Zlib, ISC: are the attribution obligations met
    by the generated NOTICE?
- [ ] Review `rejected_licenses` (GPL-2.0-only, LGPL-2.0-only, CC-BY-NC-4.0, proprietary).
      Is anything missing, such as SSPL, Commons Clause, CC-BY-SA for data, or "JSON license"?
- [ ] Ported code: translating an algorithm from another project into our tree. Does our
      process (keep the original notice, record the upstream path and commit in
      `derived_from`) meet the original license's terms? When is a reimplementation
      independent enough to need no notice?
- [ ] FreeCAD CAM (LGPL-2.1-or-later for most files, some files under other terms). We plan
      to vendor libadaptive and libarea and to port operation and post-processor logic. Are
      there per-file license checks to run before each port?
- [ ] Fixtures and test data (STEP models, reference G-code, tool libraries). Is
      third-party data in the repository licensed for redistribution?
- [ ] Is the generated `NOTICE` (from the registry, via `tools/notice/generate_notice.py`)
      enough for binary distribution, or must every license text ship with binaries?

## 3. Hosted-service obligations (AGPL section 13)

- [ ] If we run the software as a hosted service, what exactly must be offered to users who
      interact with it over a network? (For example, the source of the modified version they
      use, including our deployment-specific changes.)
- [ ] Do separate services we write and that talk to the engine over an API (billing, auth,
      job queue, web UI) become part of the "Program"? Where is the line?
- [ ] How should the offer of source appear in the hosted UI and API (link, version, commit)?
- [ ] Do customer-supplied post-processors, macros, or plugins loaded into a hosted instance
      create obligations for us or for the customer?
- [ ] Are G-code and toolpaths produced by the software affected by the AGPL? (Our working
      assumption is no, since output is not a covered work, but this should be confirmed,
      including for embedded post-processor templates.)
- [ ] Customers who modify the software and run it internally on a network: what should our
      support contracts say?

## 4. Other items

- [ ] Export control: is CAM or 5-axis toolpath software subject to export classification
      (for example, EAR or Wassenaar)? Is any action needed for an open source release?
- [ ] Warranty and liability: AGPL sections 15 and 16 disclaim warranty. CNC programs can
      damage machines and injure people. Is extra safety disclaimer language needed in the
      README, the UI, or posted G-code headers? Do support contracts need different terms?
- [ ] Trademarks: does using the names of other projects or controllers in docs or post names
      (FreeCAD, Fanuc, Haas, Heidenhain, LinuxCNC, ...) need care?
- [ ] Patents: are there known toolpath-strategy patents (for example, on adaptive or trochoidal
      clearing) to check before shipping those strategies?

## Record of review

| Date | Reviewer | Sections covered | Outcome / follow-up |
|------|----------|------------------|---------------------|
|      |          |                  |                     |
