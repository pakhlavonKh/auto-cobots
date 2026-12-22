# Standards and regulations: summaries (issue #59)

Short summaries, written in our own words, of the standards and regulations that shape the AutoCobots safety and ethics design. They are a **reading aid only**: the standards are copyrighted and must be bought from ISO, IEC or a national body. Always check the normative text before a design decision. No standard text is reproduced here.

| File | Document | Why it matters for AutoCobots |
|---|---|---|
| [iso-10218.md](iso-10218.md) | ISO 10218-1:2025 and ISO 10218-2:2025, robot and robot-application safety | risk assessment, protective stops, safety-related control, collaborative applications, cybersecurity |
| [iso-ts-15066.md](iso-ts-15066.md) | ISO/TS 15066:2016, collaborative robots | speed and separation monitoring (SSM), the model behind our stopping-distance envelope |
| [iso-3691-4.md](iso-3691-4.md) | ISO 3691-4:2023, driverless industrial trucks (AGV/AMR) | **the closest product standard for our mobile robot**: personnel detection, speed limits, zones, braking, warnings |
| [related.md](related.md) | ISO 12100, ISO 13849-1, ISO 13482, EU Machinery Regulation 2023/1230, EU AI Act, GDPR and KVKK | risk assessment method, performance levels, public zones, legal frame for AI safety functions and personal data |

The mapping from these documents to code and tests is in [`doc/safety-and-ethics/traceability-matrix.md`](../../doc/safety-and-ethics/traceability-matrix.md).

**Status of AutoCobots:** a simulation research prototype. The standards are used as design guidance. Nothing in this repository is a certified safety function or a declaration of conformity.
