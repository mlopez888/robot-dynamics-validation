#!/usr/bin/env python3
"""Focused rejection cases for the frozen calibration-data check."""
import csv
import io
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from generate_calibration_data import check_file, expected_files  # noqa: E402


class CalibrationDataCheckTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.regenerated = next(expected_files())[1]

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.path = Path(self.temporary.name) / "motion.csv"
        self.path.write_text(self.regenerated)

    def check_mutation(self, row, column, value, expected_message):
        rows = list(csv.reader(io.StringIO(self.regenerated)))
        rows[row][column] = value
        stream = io.StringIO(newline="")
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerows(rows)
        self.path.write_text(stream.getvalue())
        details = check_file(self.path, self.regenerated)
        self.assertTrue(details)
        self.assertIn(expected_message, "\n".join(details))
        self.assertIn("max absolute numeric difference", "\n".join(details))

    def test_unmodified_and_small_roundoff_pass(self):
        self.assertEqual(check_file(self.path, self.regenerated), [])
        rows = list(csv.reader(io.StringIO(self.regenerated)))
        rows[2][4] = format(float(rows[2][4]) + 5e-11, ".17g")
        stream = io.StringIO(newline="")
        csv.writer(stream, lineterminator="\n").writerows(rows)
        self.path.write_text(stream.getvalue())
        self.assertEqual(check_file(self.path, self.regenerated), [])

    def test_missing_file_rejected(self):
        self.path.unlink()
        self.assertIn("missing", check_file(self.path, self.regenerated)[0])

    def test_malformed_file_rejected(self):
        self.check_mutation(0, 1, "wrong_column", "header mismatch")
        self.check_mutation(2, 2, "not-a-number", "non-numeric value")
        self.check_mutation(2, 2, "nan", "non-finite value")

    def test_row_count_rejected(self):
        self.path.write_text("\n".join(self.regenerated.splitlines()[:-1]) + "\n")
        self.assertIn("row-count mismatch", "\n".join(check_file(self.path, self.regenerated)))

    def test_time_grid_rejected(self):
        self.check_mutation(2, 0, "0.051", "time-grid mismatch")

    def test_initial_state_rejected(self):
        rows = list(csv.reader(io.StringIO(self.regenerated)))
        self.check_mutation(1, 1, format(float(rows[1][1]) + 1e-12, ".17g"), "initial-state mismatch")

    def test_meaningful_state_change_rejected(self):
        rows = list(csv.reader(io.StringIO(self.regenerated)))
        self.check_mutation(2, 4, format(float(rows[2][4]) + 1e-7, ".17g"), "difference exceeds 1e-10")


if __name__ == "__main__":
    unittest.main()
