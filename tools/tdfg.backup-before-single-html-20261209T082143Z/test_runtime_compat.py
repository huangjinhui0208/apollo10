import hashlib
from pathlib import Path
import tempfile
import unittest

from runtime_compat import is_relative_to, sha256_file


class RuntimeCompatTest(unittest.TestCase):
    def test_streamed_hash_matches_original_bytes_across_block_boundaries(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "capture 数据.bin"
            content = bytes(range(256)) * 8193 + "原始数据\n".encode("utf-8")
            path.write_bytes(content)
            self.assertEqual(sha256_file(path), hashlib.sha256(content).hexdigest())
            self.assertEqual(sha256_file(str(path)), hashlib.sha256(content).hexdigest())
            self.assertEqual(path.read_bytes(), content)

    def test_empty_file_hash_and_missing_file_behavior(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            path = root / "empty"
            path.write_bytes(b"")
            self.assertEqual(sha256_file(path), hashlib.sha256(b"").hexdigest())
            with self.assertRaises(FileNotFoundError):
                sha256_file(root / "missing")

    def test_path_boundaries_do_not_confuse_names_with_common_prefixes(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            parent = root / "run"
            self.assertTrue(is_relative_to(parent, parent))
            self.assertTrue(is_relative_to(parent / "trace/events.csv", parent))
            self.assertTrue(is_relative_to(str(parent / "record/file.csv"), str(parent)))
            self.assertFalse(is_relative_to(root / "run-other/file.csv", parent))
            self.assertFalse(is_relative_to(root, parent))
            self.assertFalse(is_relative_to(root / "other", parent))

    def test_relative_paths_keep_pathlib_lexical_semantics(self):
        self.assertTrue(is_relative_to("run/trace/events.csv", "run"))
        self.assertFalse(is_relative_to("other/trace/events.csv", "run"))
        # Resolution is intentionally left to each existing caller.
        self.assertTrue(is_relative_to(Path("run") / ".." / "other", "run"))


if __name__ == "__main__":
    unittest.main()
