#include "msgq/visionipc/visionbuf.h"

#include <atomic>
#include <stdio.h>
#include <fcntl.h>
#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/types.h>

#ifndef __APPLE__
#include <sys/ioctl.h>
#include <linux/ioctl.h>
#endif

std::atomic<int> offset = 0;

#ifndef __APPLE__
// Android ion (kernel 4.12+ ABI), used when the device exposes /dev/ion (nPilotOS phones, to the
// openpilot chroot too). Its cached system heap gives dmabufs, which a GPU driver (KGSL) can map
// for zero-copy reads; shm files cannot be mapped that way. Readers of such a mapping must clean
// the CPU cache over the frame first: the GPU does not snoop it.
struct ion_allocation_data_v1 { uint64_t len; uint32_t heap_id_mask; uint32_t flags; uint32_t fd; uint32_t unused; };
struct ion_heap_data_v1 { char name[32]; uint32_t type; uint32_t heap_id; uint32_t reserved0, reserved1, reserved2; };
struct ion_heap_query_v1 { uint32_t cnt; uint32_t reserved0; uint64_t heaps; uint32_t reserved1, reserved2; };
#define ION_V1_IOC_ALLOC _IOWR('I', 0, struct ion_allocation_data_v1)
#define ION_V1_IOC_HEAP_QUERY _IOWR('I', 8, struct ion_heap_query_v1)
#define ION_V1_HEAP_TYPE_SYSTEM 0
#define ION_V1_FLAG_CACHED 1

// a dmabuf of len bytes from ion's system heap, or -1 when there is no usable ion
static int ion_alloc_fd(size_t len) {
  static int ion_fd = -2;
  static uint32_t heap_mask = 0;
  if (ion_fd == -2) {
    ion_fd = open("/dev/ion", O_RDWR | O_CLOEXEC);
    if (ion_fd >= 0) {
      ion_heap_data_v1 heaps[32] = {};
      ion_heap_query_v1 query = {};
      query.cnt = 32;
      query.heaps = (uint64_t)(uintptr_t)heaps;
      if (ioctl(ion_fd, ION_V1_IOC_HEAP_QUERY, &query) == 0) {
        for (uint32_t i = 0; i < query.cnt && i < 32 && !heap_mask; i++) {
          if (heaps[i].type == ION_V1_HEAP_TYPE_SYSTEM) heap_mask = 1u << heaps[i].heap_id;
        }
      }
      if (!heap_mask) {
        close(ion_fd);
        ion_fd = -1;
      }
    }
  }
  if (ion_fd < 0) return -1;
  ion_allocation_data_v1 alloc = {};
  alloc.len = len;
  alloc.heap_id_mask = heap_mask;
  alloc.flags = ION_V1_FLAG_CACHED;
  if (ioctl(ion_fd, ION_V1_IOC_ALLOC, &alloc) != 0) return -1;
  return (int)alloc.fd;
}
#endif

static void *malloc_with_fd(size_t len, int *fd) {
  char full_path[0x100];

#ifdef __APPLE__
  snprintf(full_path, sizeof(full_path)-1, "/tmp/visionbuf_%d_%d", getpid(), offset++);
#else
  snprintf(full_path, sizeof(full_path)-1, "/dev/shm/visionbuf_%d_%d", getpid(), offset++);
#endif

  *fd = open(full_path, O_RDWR | O_CREAT, 0664);
  assert(*fd >= 0);

  unlink(full_path);

  ftruncate(*fd, len);
  void *addr = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, *fd, 0);
  assert(addr != MAP_FAILED);

  return addr;
}

void VisionBuf::allocate(size_t length) {
  this->len = length;
  this->mmap_len = this->len + sizeof(uint64_t);
#ifndef __APPLE__
  int ion_buf = ion_alloc_fd(this->mmap_len);
  if (ion_buf >= 0) {
    this->fd = ion_buf;
    this->addr = mmap(NULL, this->mmap_len, PROT_READ | PROT_WRITE, MAP_SHARED, this->fd, 0);
    assert(this->addr != MAP_FAILED);
  } else
#endif
  this->addr = malloc_with_fd(this->mmap_len, &this->fd);
  this->frame_id = (uint64_t*)((uint8_t*)this->addr + this->len);
}

// Takes over fd, a buffer that another producer writes (e.g. a camera's dmabuf). The frame id is
// kept right after the frame, so the buffer must be at least len + 8 bytes.
void VisionBuf::import_fd(int import_fd, size_t length) {
  this->fd = import_fd;
  this->len = length;
  this->mmap_len = this->len + sizeof(uint64_t);
  off_t size = lseek(this->fd, 0, SEEK_END);
  assert(size >= (off_t)this->mmap_len);
  this->addr = mmap(NULL, this->mmap_len, PROT_READ | PROT_WRITE, MAP_SHARED, this->fd, 0);
  assert(this->addr != MAP_FAILED);
  this->frame_id = (uint64_t*)((uint8_t*)this->addr + this->len);
}

void VisionBuf::init_cl(cl_device_id device_id, cl_context ctx){
  int err;

  this->copy_q = clCreateCommandQueue(ctx, device_id, 0, &err);
  assert(err == 0);

  this->buf_cl = clCreateBuffer(ctx, CL_MEM_READ_WRITE | CL_MEM_USE_HOST_PTR, this->len, this->addr, &err);
  assert(err == 0);
}


void VisionBuf::import(){
  assert(this->fd >= 0);
  this->addr = mmap(NULL, this->mmap_len, PROT_READ | PROT_WRITE, MAP_SHARED, this->fd, 0);
  assert(this->addr != MAP_FAILED);

  this->frame_id = (uint64_t*)((uint8_t*)this->addr + this->len);
}


int VisionBuf::sync(int dir) {
  int err = 0;
  if (!this->buf_cl) return 0;

  if (dir == VISIONBUF_SYNC_FROM_DEVICE) {
    err = clEnqueueReadBuffer(this->copy_q, this->buf_cl, CL_FALSE, 0, this->len, this->addr, 0, NULL, NULL);
  } else {
    err = clEnqueueWriteBuffer(this->copy_q, this->buf_cl, CL_FALSE, 0, this->len, this->addr, 0, NULL, NULL);
  }

  if (err == 0){
    err = clFinish(this->copy_q);
  }

  return err;
}

int VisionBuf::free() {
  int err = 0;
  if (this->buf_cl){
    err = clReleaseMemObject(this->buf_cl);
    if (err != 0) return err;

    err = clReleaseCommandQueue(this->copy_q);
    if (err != 0) return err;
  }

  err = munmap(this->addr, this->mmap_len);
  if (err != 0) return err;

  err = close(this->fd);
  return err;
}
