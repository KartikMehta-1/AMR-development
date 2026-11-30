"""Context validation rejection tests, no source mutations or runtime calls."""

import hashlib
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import yaml

from validate_context_memory import ROOT, ROSTER, matches_snapshot, validate


class SnapshotLineEndingTests(unittest.TestCase):
    def test_text_accepts_checkout_line_endings_only(self):
        lf = b"first\nsecond\n"
        crlf = b"first\r\nsecond\r\n"
        with TemporaryDirectory() as directory:
            path = Path(directory) / "role.md"
            for stored, checkout in ((lf, crlf), (crlf, lf)):
                with self.subTest(stored=stored):
                    digest = hashlib.sha256(stored).hexdigest()
                    path.write_bytes(checkout)
                    self.assertTrue(matches_snapshot(path, digest))
                    path.write_bytes(checkout.replace(b"second", b"changed"))
                    self.assertFalse(matches_snapshot(path, digest))

    def test_native_file_requires_exact_bytes(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "board.kicad_sch"
            digest = hashlib.sha256(b"sheet\n").hexdigest()
            path.write_bytes(b"sheet\r\n")
            self.assertFalse(matches_snapshot(path, digest))
            path.write_bytes(b"sheet\n")
            self.assertTrue(matches_snapshot(path, digest))


class ContextMemoryTests(unittest.TestCase):
    def setUp(self):
        self.roster = yaml.safe_load(ROSTER.read_text(encoding="utf-8"))
        self.snapshot = yaml.safe_load(
            (ROOT / self.roster["source_snapshot"]).read_text(encoding="utf-8"))
        self.handoffs = {
            agent["name"]: yaml.safe_load((ROOT / agent["context"]).read_text(encoding="utf-8"))
            for agent in self.roster["agents"]
        }
        self.first = self.roster["agents"][0]["name"]

    def errors(self):
        return validate(ROOT, self.roster, self.snapshot, self.handoffs)

    def test_current_context_is_consistent(self):
        self.assertEqual(self.errors(), [])

    def test_changed_source_identity_detected(self):
        self.snapshot["sources"]["PCB/PCB_CONTROL_ARCHITECTURE.md"] = "0" * 64
        self.assertTrue(any("source changed: PCB/PCB_CONTROL_ARCHITECTURE.md" in e
                            and "all roles" in e for e in self.errors()))

    def test_missing_snapshot_coverage_detected(self):
        del self.snapshot["sources"]["AGENTS.md"]
        self.assertIn("source not snapshotted: AGENTS.md", self.errors())

    def test_moved_skill_keeps_historical_hash_and_current_owner(self):
        current = ".agents/skills/amr-mechanical-design/SKILL.md"
        old = ".codex/skills/amr-mechanical-design/SKILL.md"
        hashes = self.snapshot["sources"]
        del hashes[current]
        hashes[old] = hashlib.sha256((ROOT / current).read_bytes()).hexdigest()
        self.assertFalse(any(current in e or old in e for e in self.errors()))
        hashes[old] = "0" * 64
        self.assertIn(f"source changed: {current} (refresh context for amr-mechanical-engineer)",
                      self.errors())
        hashes[current] = hashes[old]
        self.assertIn(f"duplicate snapshot coverage: {current}", self.errors())

    def test_renamed_validation_skill_uses_original_snapshot_digest(self):
        current = ".agents/skills/amr-software-validation/SKILL.md"
        self.snapshot["sources"][".codex/skills/amr-test-runner/SKILL.md"] = "0" * 64
        errors = self.errors()
        self.assertNotIn(f"source not snapshotted: {current}", errors)
        self.assertTrue(any(f"source changed: {current}" in error
                            and "amr-test-engineer" in error for error in errors))

    def test_role_source_change_identifies_specific_consumer(self):
        ref = "STM/STM_Firmware_AMR_v2/Core/Src/control_state.c"
        self.snapshot["sources"][ref] = "0" * 64
        changes = [e for e in self.errors() if f"source changed: {ref}" in e]
        self.assertEqual(len(changes), 1)
        self.assertIn("amr-firmware-engineer", changes[0])
        self.assertNotIn("all roles", changes[0])

    def test_external_source_rejected(self):
        self.snapshot["sources"]["../outside.md"] = "0" * 64
        self.assertTrue(any("escapes repository" in e for e in self.errors()))

    def test_invalid_hash_rejected(self):
        self.snapshot["sources"]["AGENTS.md"] = "not-a-hash"
        self.assertIn("invalid SHA256 for AGENTS.md", self.errors())

    def test_swapped_role_identity_rejected(self):
        self.handoffs[self.first]["agent"] = "another-role"
        self.assertTrue(any("identity mismatch" in e for e in self.errors()))

    def test_unreviewed_orientation_cannot_claim_task_results(self):
        self.handoffs[self.first]["status"] = "orientation_only"
        self.handoffs[self.first]["last_handoff"] = "docs/agentic/work/team-bootstrap.md"
        self.assertTrue(any("orientation cannot claim" in e for e in self.errors()))

    def test_task_handoff_requires_evidence_packet(self):
        self.handoffs[self.first]["status"] = "task_handoff"
        self.handoffs[self.first]["last_handoff"] = None
        self.assertTrue(any("needs a task packet" in e for e in self.errors()))

    def test_missing_role_source_detected(self):
        self.handoffs[self.first]["source_refs"].append("missing-source.md")
        self.snapshot["sources"]["missing-source.md"] = "0" * 64
        self.assertTrue(any("missing context source file" in e for e in self.errors()))

    def test_invalid_date_rejected(self):
        self.handoffs[self.first]["updated_at"] = "yesterday"
        self.assertTrue(any("invalid updated_at" in e for e in self.errors()))

    def test_duplicate_context_path_detected(self):
        self.roster["agents"][1]["context"] = self.roster["agents"][0]["context"]
        self.assertTrue(any("duplicate role context" in e for e in self.errors()))

    def test_missing_boot_reference_detected(self):
        self.roster["shared_context"] = "docs/agentic/the-amr-guy_context.md"
        self.assertTrue(any("config does not reference" in e for e in self.errors()))

    def test_role_handoff_links_existing_task_packet(self):
        memory = self.handoffs[self.first]
        memory["status"] = "task_handoff"
        memory["last_handoff"] = "docs/agentic/work/team-bootstrap.md"
        self.assertEqual(self.errors(), [])

    def test_bad_source_refs_type_rejected(self):
        self.handoffs[self.first]["source_refs"] = "AGENTS.md"
        self.assertTrue(any("must be a list" in e for e in self.errors()))


if __name__ == "__main__":
    unittest.main()
