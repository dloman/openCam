# LIC1: License text and compliance setup

Lane: infra
Review level: light
Spec / contract: docs/decisions/0002, CONTRIBUTING.md, registry.yaml
Depends on: frozen ports, fakes, and fixtures only (no in-progress packages)
Owns: LICENSE, NOTICE generation, .github/

## Goal

Replace the LICENSE placeholder with the exact AGPL-3.0 text from gnu.org; add NOTICE generation from the registry (third-party licenses and ported-code notices); enable DCO sign-off checking in CI; prepare a short checklist for the founder's lawyer review (license choice, compatibility list, hosted-service obligations).

## Done when

- [ ] LICENSE matches the official text byte for byte
- [x] ~~CI rejects commits without Signed-off-by~~ dropped by the founder (2026-12-22); `dco.yml` removed
- [ ] NOTICE generated from the registry
- [ ] Lawyer checklist in docs/legal/
- [ ] Boundary, registry, and license-header checks pass

## Out of scope

- Legal advice itself
