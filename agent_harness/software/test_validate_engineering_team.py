"""Offline validator tests using current sources; no agent or hardware calls."""

from copy import deepcopy
import unittest

import yaml

from validate_engineering_team import INDEX, ROOT, ROSTER, local_path, validate


class TeamValidationTests(unittest.TestCase):
    def setUp(self):
        self.roster = yaml.safe_load(ROSTER.read_text(encoding="utf-8"))
        self.index = yaml.safe_load(INDEX.read_text(encoding="utf-8"))

    def test_current_team_is_consistent(self):
        self.assertEqual(validate(ROOT, self.roster, self.index), [])

    def test_duplicate_names_rejected(self):
        self.roster["agents"].append(deepcopy(self.roster["agents"][0]))
        self.assertIn("duplicate agent names", validate(ROOT, self.roster, self.index))

    def test_unknown_review_consumer_rejected(self):
        self.roster["agents"][0]["reviewers"] = ["not-a-team-member"]
        self.assertTrue(any("invalid reviewer" in e for e in validate(ROOT, self.roster, self.index)))

    def test_config_identity_mismatch_rejected(self):
        self.roster["agents"][0]["config"] = self.roster["agents"][1]["config"]
        self.assertTrue(any("name mismatch" in e for e in validate(ROOT, self.roster, self.index)))

    def test_unrouted_skill_rejected(self):
        self.roster["agents"][0]["skills"].remove(".agents/skills/amr-team-coordination/SKILL.md")
        self.assertTrue(any("every repo skill" in e for e in validate(ROOT, self.roster, self.index)))

    def test_missing_collateral_rejected(self):
        self.index["assets"][0]["path"] = "not-a-real-source.md"
        self.assertTrue(any("missing source" in e for e in validate(ROOT, self.roster, self.index)))

    def test_missing_role_context_rejected(self):
        self.roster["agents"][0]["context"] = "missing-role-context.yaml"
        self.assertTrue(any("missing source" in e for e in validate(ROOT, self.roster, self.index)))

    def test_missing_shared_context_rejected(self):
        self.roster["shared_context"] = "missing-project-brief.md"
        self.assertTrue(any("missing source" in e for e in validate(ROOT, self.roster, self.index)))

    def test_missing_delegation_policy_rejected(self):
        self.roster["delegation_policy"] = "missing-policy.md"
        self.assertTrue(any("missing source" in e for e in validate(ROOT, self.roster, self.index)))

    def test_absent_delegation_policy_rejected(self):
        del self.roster["delegation_policy"]
        self.assertIn("missing team reference: delegation_policy", validate(ROOT, self.roster, self.index))

    def test_policy_must_be_shared(self):
        self.roster["shared_sources"].remove(self.roster["delegation_policy"])
        self.assertIn("delegation policy must be a shared source", validate(ROOT, self.roster, self.index))

    def test_config_policy_link_required(self):
        self.roster["delegation_policy"] = "docs/agentic/agent_tool_permissions.md"
        self.assertTrue(any("missing delegation policy boot link" in e
                            for e in validate(ROOT, self.roster, self.index)))

    def test_unknown_owner_rejected(self):
        self.index["assets"][0]["owner"] = "not-a-team-member"
        self.assertTrue(any("unknown collateral owner" in e for e in validate(ROOT, self.roster, self.index)))

    def test_readonly_mode_requires_readonly_config(self):
        self.roster["agents"][0]["mode"] = "read_only"
        self.assertTrue(any("reviewer config must" in e for e in validate(ROOT, self.roster, self.index)))

    def test_reference_escape_rejected(self):
        for value in ("../outside.md", "C:/outside.md", "/outside.md", "docs\\outside.md"):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    local_path(ROOT, value)


if __name__ == "__main__":
    unittest.main()
