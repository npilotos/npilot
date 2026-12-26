#!/usr/bin/env python3
import os
import shutil
import threading
from openpilot.system.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.system.loggerd.config import get_available_bytes, get_available_percent
from openpilot.system.loggerd.uploader import listdir_by_creation
from openpilot.system.loggerd.xattr_cache import getxattr

MIN_BYTES = 5 * 1024 * 1024 * 1024
MIN_PERCENT = 15
EMERGENCY_BYTES = MIN_BYTES // 2
EMERGENCY_PERCENT = MIN_PERCENT - 5

DELETE_LAST = ['boot', 'crash']

PRESERVE_ATTR_NAME = 'user.preserve'
PRESERVE_ATTR_VALUE = b'1'
PRESERVE_COUNT = 5

SD_ROOT = os.getenv("SD_ROOT", "/mnt/sd")
SD_MIN_PERCENT = 2
PART_SUFFIX = ".part"
OLD_SUFFIX = ".old"


def has_preserve_xattr(d: str, root: str | None = None) -> bool:
  return getxattr(os.path.join(root or Paths.log_root(), d), PRESERVE_ATTR_NAME) == PRESERVE_ATTR_VALUE


def get_preserved_segments(dirs_by_creation: list[str], root: str | None = None) -> set[str]:
  # skip deleting most recent N preserved segments (and their prior segment)
  preserved = set()
  for n, d in enumerate(filter(lambda d: has_preserve_xattr(d, root), reversed(dirs_by_creation))):
    if n == PRESERVE_COUNT:
      break
    date_str, _, seg_str = d.rpartition("--")

    # ignore non-segment directories
    if not date_str:
      continue
    try:
      seg_num = int(seg_str)
    except ValueError:
      continue

    # preserve segment and two prior
    for _seg_num in range(max(0, seg_num - 2), seg_num + 1):
      preserved.add(f"{date_str}--{_seg_num}")

  return preserved


def is_segment(d: str) -> bool:
  date_str, _, seg_str = d.rpartition("--")
  return bool(date_str) and seg_str.isdigit()


def sd_log_root() -> str | None:
  if not os.path.ismount(SD_ROOT):
    return None
  root = os.path.join(SD_ROOT, "realdata")
  return root if os.path.isdir(root) else None


def dir_size(path: str) -> int:
  return sum(e.stat(follow_symlinks=False).st_size for e in os.scandir(path) if e.is_file(follow_symlinks=False))


def fsync_path(path: str) -> None:
  fd = os.open(path, os.O_RDONLY)
  try:
    os.fsync(fd)
  finally:
    os.close(fd)


def sd_delete(sd: str, d: str) -> bool:
  path = os.path.join(sd, d)
  try:
    cloudlog.info(f"deleting {path}")
    shutil.rmtree(path)
  except OSError:
    cloudlog.exception(f"issue deleting {path}")
    return False
  link = os.path.join(Paths.log_root(), d)
  if os.path.islink(link):
    try:
      os.unlink(link)
    except OSError:
      cloudlog.exception(f"issue removing {link}")
  return True


def sd_make_room(sd: str, need: int) -> bool:
  while True:
    st = os.statvfs(sd)
    total = st.f_blocks * st.f_frsize
    reserve = total * SD_MIN_PERCENT // 100
    if need > total - reserve:
      return False
    if st.f_bavail * st.f_frsize - need >= reserve:
      return True
    dirs = listdir_by_creation(sd)
    preserved = get_preserved_segments(dirs, sd)
    if not any(sd_delete(sd, d) for d in sorted(dirs, key=lambda d: d in preserved)):
      return False


def move_to_sd(sd: str, d: str) -> bool:
  src = os.path.join(Paths.log_root(), d)
  dst = os.path.join(sd, d)
  tmp = dst + PART_SUFFIX
  old = src + OLD_SUFFIX
  try:
    if not sd_make_room(sd, dir_size(src)):
      return False
    cloudlog.info(f"moving {src} to {dst}")
    shutil.rmtree(tmp, ignore_errors=True)
    shutil.copytree(src, tmp)
    for name in os.listdir(tmp):
      fsync_path(os.path.join(tmp, name))
    fsync_path(tmp)
    shutil.rmtree(dst, ignore_errors=True)
    os.rename(tmp, dst)
    fsync_path(sd)
    os.rename(src, old)
    os.symlink(dst, src)
  except OSError:
    cloudlog.exception(f"issue moving {src} to {sd}")
    shutil.rmtree(tmp, ignore_errors=True)
    return False

  try:
    shutil.rmtree(old)
  except OSError:
    cloudlog.exception(f"issue deleting {old}")
  return True


def sync_sd_links(sd: str) -> None:
  root = Paths.log_root()
  try:
    for d in os.listdir(root):
      link = os.path.join(root, d)
      if os.path.islink(link) and not os.path.exists(link):
        os.unlink(link)
    for d in os.listdir(sd):
      if is_segment(d) and not os.path.lexists(os.path.join(root, d)):
        os.symlink(os.path.join(sd, d), os.path.join(root, d))
  except OSError:
    cloudlog.exception("sync_sd_links failed")


def deleter_thread(exit_event: threading.Event):
  while not exit_event.is_set():
    available_bytes = get_available_bytes(default=MIN_BYTES + 1)
    available_percent = get_available_percent(default=MIN_PERCENT + 1)
    out_of_bytes = available_bytes < MIN_BYTES
    out_of_percent = available_percent < MIN_PERCENT
    sd = sd_log_root()

    if out_of_percent or out_of_bytes:
      emergency = available_bytes < EMERGENCY_BYTES or available_percent < EMERGENCY_PERCENT
      dirs = listdir_by_creation(Paths.log_root())
      preserved_dirs = get_preserved_segments(dirs)

      # remove the earliest directory we can
      for delete_dir in sorted(dirs, key=lambda d: (d in DELETE_LAST, d in preserved_dirs)):
        delete_path = os.path.join(Paths.log_root(), delete_dir)

        if os.path.islink(delete_path):
          continue

        if any(name.endswith(".lock") for name in os.listdir(delete_path)):
          continue

        if sd is not None and not emergency and is_segment(delete_dir) and move_to_sd(sd, delete_dir):
          break

        try:
          cloudlog.info(f"deleting {delete_path}")
          shutil.rmtree(delete_path)
          break
        except OSError:
          cloudlog.exception(f"issue deleting {delete_path}")
      exit_event.wait(.1)
    else:
      if sd is not None:
        sync_sd_links(sd)
      exit_event.wait(30)


def main():
  deleter_thread(threading.Event())


if __name__ == "__main__":
  main()
