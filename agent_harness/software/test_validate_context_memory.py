"""Context validation rejection tests, no source mutations or runtime calls."""

import unittest

import yaml

from validate_context_memory import ROOT, ROSTER, validate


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
