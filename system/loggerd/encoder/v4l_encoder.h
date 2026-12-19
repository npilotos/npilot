#pragma once

#include "common/queue.h"
#include "system/loggerd/encoder/encoder.h"

#define BUF_IN_COUNT 7
#define BUF_OUT_COUNT 6

class V4LEncoder : public VideoEncoder {
public:
  V4LEncoder(const EncoderInfo &encoder_info, int in_width, int in_height);
  ~V4LEncoder();
  int encode_frame(VisionBuf* buf, VisionIpcBufExtra *extra);
  void encoder_open();
  void encoder_close();

private:
  int fd;
  // nPilotOS (Galaxy S20): the kona msm_vidc driver (kernel 4.19), see v4l_encoder.cc
  bool kona = false;
  unsigned int in_sizeimage = 0, in_stride = 0, in_scanlines = 0;
  // frames from buffers smaller than the driver's input size are copied here (the main frame in the wide stream)
  VisionBuf buf_in_copy[BUF_IN_COUNT];
  VisionBuf buf_in_meta[BUF_IN_COUNT];

  bool is_open = false;
  int segment_num = -1;
  int counter = 0;

  SafeQueue<VisionIpcBufExtra> extras;

  static void dequeue_handler(V4LEncoder *e);
  std::thread dequeue_handler_thread;

  VisionBuf buf_out[BUF_OUT_COUNT];
  SafeQueue<unsigned int> free_buf_in;
};
