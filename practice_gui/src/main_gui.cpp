#include <SoapySDR/Device.h>
#include <SoapySDR/Formats.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"
#include <GLFW/glfw3.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using Complex = std::complex<float>;

static std::vector<bool> string_to_bits(const std::string &str) {
  std::vector<bool> bits;
  bits.reserve(str.size() * 8);
  for (unsigned char c : str)
    for (int i = 7; i >= 0; --i)
      bits.push_back((c >> i) & 1);
  return bits;
}

static std::vector<Complex> bpsk(const std::vector<bool> &bits) {
  std::vector<Complex> sym;
  sym.reserve(bits.size());
  for (bool b : bits)
    sym.emplace_back(b ? 1.0f : -1.0f, 0.0f);
  return sym;
}

static std::vector<Complex> qpsk(const std::vector<bool> &bits) {
  std::vector<Complex> sym;
  sym.reserve((bits.size() + 1) / 2);
  constexpr float scale = 0.70710678f;
  for (size_t i = 0; i + 1 < bits.size(); i += 2)
    sym.emplace_back(bits[i] ? scale : -scale, bits[i + 1] ? scale : -scale);
  return sym;
}

template <typename T>
static std::vector<T> upsample(const std::vector<T> &symbols, size_t factor) {
  std::vector<T> out;
  out.reserve(symbols.size() * factor);
  for (const auto &s : symbols) {
    out.push_back(s);
    for (size_t i = 1; i < factor; ++i)
      out.push_back(T{});
  }
  return out;
}

template <typename T>
static std::vector<T> convolution(const std::vector<T> &samples, size_t h_size,
                                  float scale) {
  std::vector<float> h(h_size, 1.0f * scale);
  std::vector<T> out;
  if (samples.empty())
    return out;
  out.reserve(samples.size() + h.size() - 1);
  for (size_t n = 0; n < samples.size() + h.size() - 1; ++n) {
    T sum{};
    for (size_t k = 0; k < samples.size(); ++k)
      if (n >= k && n - k < h.size())
        sum += samples[k] * h[n - k];
    out.push_back(sum);
  }
  return out;
}

struct Shared {
  std::atomic<bool> running{true};
  std::atomic<bool> want_connect{false};
  std::atomic<bool> connected{false};

  std::mutex cfg_mutex;
  std::string uri = "usb:";
  std::string message = "SIBGUTI_IKS431";

  std::atomic<int> mod_qpsk{1};
  std::atomic<int> amplitude{2000};
  std::atomic<int> sps{10};
  std::atomic<int> tx_h{10};
  std::atomic<float> tx_h_scale{1.0f};
  std::atomic<int> blocks{3};
  std::atomic<int> silence{1920};
  std::atomic<bool> tx_on{true};
  std::atomic<bool> rebuild{true};
  std::atomic<size_t> n_bits{0}, n_syms{0}, n_samps{0};

  std::atomic<float> rx_gain{40.0f}, tx_gain{-20.0f};
  std::atomic<float> rx_freq{850.0f}, tx_freq{800.0f};

  std::atomic<bool> rx_on{true};
  std::atomic<int> rx_h{10};
  std::atomic<float> rx_h_scale{0.1f};
  std::atomic<bool> record{false};
  std::atomic<bool> decimate{true};
  std::atomic<int> strobe{5};
  std::atomic<float> rot_deg{0.0f};
  std::atomic<int> pts{1500};
  std::atomic<float> plot_scale{2.5f};

  std::atomic<int> peak{0};
  std::atomic<double> cfo_khz{0.0};
  std::mutex status_mutex;
  std::string status = "Отключено. Нажать URI и 'Подключиться'.";
  std::mutex log_mutex;
  std::vector<std::string> log;

  std::mutex plot_mutex;
  std::vector<double> tx_i, tx_q;
  std::vector<double> rx_i, rx_q;
  std::vector<double> con_i, con_q;
};

static Shared g;

static void log_line(const std::string &s) {
  std::lock_guard<std::mutex> lk(g.log_mutex);
  g.log.push_back(s);
  if (g.log.size() > 400)
    g.log.erase(g.log.begin(), g.log.begin() + (g.log.size() - 400));
}

static void set_status(const std::string &s) {
  std::lock_guard<std::mutex> lk(g.status_mutex);
  g.status = s;
}

static void clear_plots() {
  std::lock_guard<std::mutex> lk(g.plot_mutex);
  g.con_i.clear(); g.con_q.clear();
  g.rx_i.clear();  g.rx_q.clear();
  g.peak = 0; g.cfo_khz = 0.0;
}

static void on_sigint(int) {
  g.running = false;
  g.want_connect = false;
  signal(SIGINT, SIG_DFL);
}

static void sdr_worker() {
  while (g.running) {
    if (!g.want_connect) {
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
      continue;
    }
    std::string uri;
    {
      std::lock_guard<std::mutex> lk(g.cfg_mutex);
      uri = g.uri;
    }
    set_status("Подключение к " + uri + "...");

    SoapySDRKwargs args = {};
    SoapySDRKwargs_set(&args, "driver", "plutosdr");
    SoapySDRKwargs_set(&args, "uri", uri.c_str());
    SoapySDRKwargs_set(&args, "loopback", "0");
    SoapySDRDevice *sdr = SoapySDRDevice_make(&args);
    SoapySDRKwargs_clear(&args);
    if (!sdr) {
      g.connected = false;
      g.want_connect = false;
      set_status(std::string("Ошибка подключения: ") + SoapySDRDevice_lastError());
      log_line("connect fail: " + std::string(SoapySDRDevice_lastError()));
      continue;
    }

    float a_rxg = g.rx_gain.load(), a_txg = g.tx_gain.load();
    float a_rxf = g.rx_freq.load(), a_txf = g.tx_freq.load();
    SoapySDRDevice_setSampleRate(sdr, SOAPY_SDR_RX, 0, 1e6);
    SoapySDRDevice_setSampleRate(sdr, SOAPY_SDR_TX, 0, 1e6);
    SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_RX, 0, a_rxf * 1e6, nullptr);
    SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_TX, 0, a_txf * 1e6, nullptr);

    size_t ch[] = {0};
    SoapySDRStream *rxs = SoapySDRDevice_setupStream(sdr, SOAPY_SDR_RX, SOAPY_SDR_CS16, ch, 1, nullptr);
    SoapySDRStream *txs = SoapySDRDevice_setupStream(sdr, SOAPY_SDR_TX, SOAPY_SDR_CS16, ch, 1, nullptr);
    if (!rxs || !txs) {
      if (rxs) SoapySDRDevice_closeStream(sdr, rxs);
      if (txs) SoapySDRDevice_closeStream(sdr, txs);
      SoapySDRDevice_unmake(sdr);
      g.connected = false;
      g.want_connect = false;
      set_status("Ошибка создания потоков RX/TX");
      continue;
    }
    SoapySDRDevice_setGain(sdr, SOAPY_SDR_RX, 0, a_rxg);
    SoapySDRDevice_setGain(sdr, SOAPY_SDR_TX, 0, a_txg);
    size_t rx_mtu = SoapySDRDevice_getStreamMTU(sdr, rxs);
    size_t tx_mtu = SoapySDRDevice_getStreamMTU(sdr, txs);
    SoapySDRDevice_activateStream(sdr, rxs, 0, 0, 0);
    SoapySDRDevice_activateStream(sdr, txs, 0, 0, 0);
    g.connected = true;
    g.rebuild = true;
    clear_plots();
    set_status("Подключено: " + uri);
    log_line("connected: " + uri);

    std::vector<int16_t> rxbuf(2 * rx_mtu), txbuf(2 * tx_mtu), zerobuf(2 * tx_mtu, 0);
    std::vector<int16_t> payload;
    size_t sig_samples = 0;
    int cur_sps = g.sps.load();
    FILE *f_tx = nullptr, *f_raw = nullptr, *f_filt = nullptr;
    bool was_rec = false;
    int peak = 0;
    Complex rot(0, 0);
    const long timeoutUs = 1000000;
    const long long base_time = SoapySDRDevice_getHardwareTime(sdr, nullptr);

    for (size_t it = 0; g.running && g.want_connect; ++it) {
      float v;
      v = g.rx_gain.load();
      if (fabsf(v - a_rxg) > 0.05f) { SoapySDRDevice_setGain(sdr, SOAPY_SDR_RX, 0, v); a_rxg = v; }
      v = g.tx_gain.load();
      if (fabsf(v - a_txg) > 0.05f) { SoapySDRDevice_setGain(sdr, SOAPY_SDR_TX, 0, v); a_txg = v; }
      v = g.rx_freq.load();
      if (fabsf(v - a_rxf) > 0.001f) { SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_RX, 0, v * 1e6, nullptr); a_rxf = v; }
      v = g.tx_freq.load();
      if (fabsf(v - a_txf) > 0.001f) { SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_TX, 0, v * 1e6, nullptr); a_txf = v; }

      if (g.rebuild.exchange(false)) {
        std::string msg;
        {
          std::lock_guard<std::mutex> lk(g.cfg_mutex);
          msg = g.message;
        }
        cur_sps = g.sps.load();
        auto bits = string_to_bits(msg);
        auto syms = g.mod_qpsk.load() ? qpsk(bits) : bpsk(bits);
        auto up = upsample(syms, (size_t)cur_sps);
        auto base = convolution(up, (size_t)g.tx_h.load(), g.tx_h_scale.load());
        sig_samples = base.size();
        payload.assign(2 * sig_samples, 0);
        float amp = (float)g.amplitude.load();
        for (size_t i = 0; i < sig_samples; ++i) {
          payload[2 * i]     = (int16_t)std::clamp(base[i].real() * amp, -32768.f, 32767.f);
          payload[2 * i + 1] = (int16_t)std::clamp(base[i].imag() * amp, -32768.f, 32767.f);
        }
        g.n_bits = bits.size();
        g.n_syms = syms.size();
        g.n_samps = sig_samples;
        {
          std::lock_guard<std::mutex> lk(g.plot_mutex);
          g.tx_i.clear(); g.tx_q.clear();
          size_t n = std::min<size_t>(sig_samples, 400);
          for (size_t i = 0; i < n; ++i) {
            g.tx_i.push_back(base[i].real());
            g.tx_q.push_back(base[i].imag());
          }
        }
        log_line("rebuild: bits=" + std::to_string(bits.size()) +
                 " syms=" + std::to_string(syms.size()) +
                 " samples=" + std::to_string(sig_samples));
      }

      bool rec = g.record.load();
      if (rec && !was_rec) {
        f_tx = fopen("txdata.pcm", "wb");
        f_raw = fopen("rxraw.pcm", "wb");
        f_filt = fopen("rxdata.pcm", "wb");
        was_rec = true;
        log_line("record ON");
      } else if (!rec && was_rec) {
        if (f_tx)   { fclose(f_tx);   f_tx = nullptr; }
        if (f_raw)  { fclose(f_raw);  f_raw = nullptr; }
        if (f_filt) { fclose(f_filt); f_filt = nullptr; }
        was_rec = false;
        log_line("record OFF");
      }

      if (g.rx_on.load()) {
        void *rb[] = {rxbuf.data()};
        int flags = 0;
        long long tns = 0;
        int sr = SoapySDRDevice_readStream(sdr, rxs, rb, rx_mtu, &flags, &tns, timeoutUs);
        if (sr > 0) {
          if (f_raw) fwrite(rxbuf.data(), sizeof(int16_t), 2 * sr, f_raw);
          for (int i = 0; i < 2 * sr; ++i) peak = std::max(peak, abs(rxbuf[i]));
          for (int i = 1; i < sr; ++i) {
            Complex cur(rxbuf[2 * i], rxbuf[2 * i + 1]);
            Complex prv(rxbuf[2 * (i - 1)], rxbuf[2 * (i - 1) + 1]);
            rot += cur * std::conj(prv);
          }
          std::vector<Complex> rx(sr);
          for (int i = 0; i < sr; ++i) rx[i] = Complex(rxbuf[2 * i], rxbuf[2 * i + 1]);
          auto filt = convolution(rx, (size_t)g.rx_h.load(), g.rx_h_scale.load());
          if (f_filt) {
            std::vector<int16_t> out(2 * filt.size());
            for (size_t i = 0; i < filt.size(); ++i) {
              out[2 * i]     = (int16_t)std::clamp(filt[i].real(), -32768.f, 32767.f);
              out[2 * i + 1] = (int16_t)std::clamp(filt[i].imag(), -32768.f, 32767.f);
            }
            fwrite(out.data(), sizeof(int16_t), out.size(), f_filt);
          }
          float rr = g.rot_deg.load() * (float)M_PI / 180.f;
          double cr = cos(rr), srn = sin(rr);
          int step = (g.decimate.load() && cur_sps > 1) ? cur_sps : 1;
          int off  = (g.decimate.load() && cur_sps > 1) ? (g.strobe.load() % cur_sps) : 0;
          {
            std::lock_guard<std::mutex> lk(g.plot_mutex);
            for (size_t i = off; i < filt.size(); i += step) {
              double I = filt[i].real(), Q = filt[i].imag();
              g.con_i.push_back(I * cr - Q * srn);
              g.con_q.push_back(I * srn + Q * cr);
            }
            int cap = g.pts.load();
            if ((int)g.con_i.size() > cap) {
              size_t ex = g.con_i.size() - cap;
              g.con_i.erase(g.con_i.begin(), g.con_i.begin() + ex);
              g.con_q.erase(g.con_q.begin(), g.con_q.begin() + ex);
            }
            size_t wl = std::min<size_t>(filt.size(), 250);
            g.rx_i.clear(); g.rx_q.clear();
            for (size_t i = 0; i < wl; ++i) {
              g.rx_i.push_back(filt[i].real());
              g.rx_q.push_back(filt[i].imag());
            }
          }
        }
      }
      if (it % 50 == 0) {
        g.peak = peak;
        g.cfo_khz = std::arg(rot) * 1e6 / (2.0 * M_PI) / 1e3;
        peak = 0;
        rot = Complex(0, 0);
      }

      if (g.tx_on.load() && sig_samples > 0) {
        long long tx_time = base_time + (long long)(it + 1) * 4LL * 1000 * 1000;
        std::fill(txbuf.begin(), txbuf.end(), 0);
        size_t block = 6 + sig_samples;
        int nb = g.blocks.load();
        for (int b = 0; b < nb; ++b) {
          size_t off = (size_t)b * block;
          if (off + block > tx_mtu) break;
          size_t o = 2 * off;
          txbuf[o + 0] = (int16_t)0xffff;
          txbuf[o + 1] = (int16_t)0xffff;
          for (int i = 0; i < 8; ++i)
            txbuf[o + 2 + i] = (int16_t)(((uint8_t)((tx_time >> (8 * i)) & 0xff)) << 4);
          txbuf[o + 10] = (int16_t)0xffff;
          txbuf[o + 11] = (int16_t)0xffff;
          size_t s0 = off + 6;
          for (size_t s = 0; s < sig_samples; ++s) {
            txbuf[2 * (s0 + s)]     = payload[2 * s];
            txbuf[2 * (s0 + s) + 1] = payload[2 * s + 1];
          }
        }
        if (f_tx) fwrite(txbuf.data(), sizeof(int16_t), txbuf.size(), f_tx);
        void *tb[] = {txbuf.data()};
        int flags = SOAPY_SDR_HAS_TIME;
        SoapySDRDevice_writeStream(sdr, txs, (const void *const *)tb, tx_mtu, &flags, tx_time, timeoutUs);
        long long zt = tx_time + (long long)g.silence.load() * 1000LL;
        void *zb[] = {zerobuf.data()};
        flags = SOAPY_SDR_HAS_TIME;
        SoapySDRDevice_writeStream(sdr, txs, (const void *const *)zb, tx_mtu, &flags, zt, timeoutUs);
      }
    }

    if (f_tx)   { fclose(f_tx);   f_tx = nullptr; }
    if (f_raw)  { fclose(f_raw);  f_raw = nullptr; }
    if (f_filt) { fclose(f_filt); f_filt = nullptr; }
    SoapySDRDevice_deactivateStream(sdr, rxs, 0, 0);
    SoapySDRDevice_deactivateStream(sdr, txs, 0, 0);
    SoapySDRDevice_closeStream(sdr, rxs);
    SoapySDRDevice_closeStream(sdr, txs);
    SoapySDRDevice_unmake(sdr);
    g.connected = false;
    clear_plots();
    set_status("Отключено от " + uri);
    log_line("disconnected");
  }
}

static void apply_theme() {
  ImGuiStyle &s = ImGui::GetStyle();
  s.WindowRounding = 2.f; s.ChildRounding = 2.f; s.FrameRounding = 2.f;
  s.GrabRounding = 2.f; s.TabRounding = 2.f; s.ScrollbarRounding = 2.f;
  s.WindowPadding = ImVec2(10, 10); s.FramePadding = ImVec2(8, 4);
  s.ItemSpacing = ImVec2(8, 6); s.GrabMinSize = 12.f;
  ImVec4 *c = s.Colors;
  c[ImGuiCol_WindowBg]        = ImVec4(0.10f, 0.10f, 0.12f, 1.f);
  c[ImGuiCol_ChildBg]         = ImVec4(0.13f, 0.13f, 0.15f, 1.f);
  c[ImGuiCol_Border]          = ImVec4(0.28f, 0.26f, 0.22f, 0.7f);
  c[ImGuiCol_FrameBg]         = ImVec4(0.18f, 0.17f, 0.16f, 1.f);
  c[ImGuiCol_FrameBgHovered]  = ImVec4(0.24f, 0.22f, 0.18f, 1.f);
  c[ImGuiCol_FrameBgActive]   = ImVec4(0.30f, 0.26f, 0.20f, 1.f);
  c[ImGuiCol_TitleBg]         = ImVec4(0.10f, 0.10f, 0.12f, 1.f);
  c[ImGuiCol_TitleBgActive]   = ImVec4(0.14f, 0.12f, 0.10f, 1.f);
  c[ImGuiCol_Tab]             = ImVec4(0.16f, 0.15f, 0.14f, 1.f);
  c[ImGuiCol_TabHovered]      = ImVec4(0.85f, 0.55f, 0.15f, 0.8f);
#if IMGUI_VERSION_NUM >= 19100
  c[ImGuiCol_TabSelected]     = ImVec4(0.75f, 0.45f, 0.10f, 1.f);
#else
  c[ImGuiCol_TabActive]       = ImVec4(0.75f, 0.45f, 0.10f, 1.f);
#endif
  c[ImGuiCol_SliderGrab]      = ImVec4(0.95f, 0.60f, 0.15f, 1.f);
  c[ImGuiCol_SliderGrabActive]= ImVec4(1.00f, 0.75f, 0.30f, 1.f);
  c[ImGuiCol_Button]          = ImVec4(0.22f, 0.20f, 0.17f, 1.f);
  c[ImGuiCol_ButtonHovered]   = ImVec4(0.80f, 0.50f, 0.12f, 1.f);
  c[ImGuiCol_ButtonActive]    = ImVec4(0.95f, 0.62f, 0.18f, 1.f);
  c[ImGuiCol_CheckMark]       = ImVec4(0.98f, 0.65f, 0.20f, 1.f);
  c[ImGuiCol_Header]          = ImVec4(0.22f, 0.20f, 0.17f, 1.f);
  c[ImGuiCol_HeaderHovered]   = ImVec4(0.80f, 0.50f, 0.12f, 0.8f);
  c[ImGuiCol_Separator]       = ImVec4(0.28f, 0.26f, 0.22f, 1.f);
}

int main(int argc, char *argv[]) {
  if (argc >= 2) {
    std::lock_guard<std::mutex> lk(g.cfg_mutex);
    g.uri = argv[1];
  }
  signal(SIGINT, on_sigint);
  if (!glfwInit()) return -1;
  GLFWwindow *win = glfwCreateWindow(1400, 860, "PlutoSDR · стенд свёртки / QPSK", nullptr, nullptr);
  if (!win) { glfwTerminate(); return -1; }
  glfwMakeContextCurrent(win);
  glfwSwapInterval(1);
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImPlot::CreateContext();
  ImGuiIO &io = ImGui::GetIO();
  const ImWchar *cyr = io.Fonts->GetGlyphRangesCyrillic();
  ImFont *f = io.Fonts->AddFontFromFileTTF("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16.f, nullptr, cyr);
  if (!f) io.Fonts->AddFontFromFileTTF("/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf", 16.f, nullptr, cyr);
  apply_theme();
  ImGui_ImplGlfw_InitForOpenGL(win, true);
  ImGui_ImplOpenGL3_Init("#version 130");
  std::thread worker(sdr_worker);

  char uri_buf[128], msg_buf[256];
  {
    std::lock_guard<std::mutex> lk(g.cfg_mutex);
    strncpy(uri_buf, g.uri.c_str(), 127); uri_buf[127] = 0;
    strncpy(msg_buf, g.message.c_str(), 255); msg_buf[255] = 0;
  }

  while (!glfwWindowShouldClose(win) && g.running) {
    glfwPollEvents();
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    int ww, wh;
    glfwGetWindowSize(win, &ww, &wh);
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2((float)ww, (float)wh));
    ImGui::Begin("root", nullptr,
        ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse |
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);

    const float status_h = 34.f;
    float page_h = ImGui::GetContentRegionAvail().y - status_h;

    if (ImGui::BeginTabBar("pages")) {
      if (ImGui::BeginTabItem("Стенд")) {
        ImGui::BeginChild("stand", ImVec2(0, page_h), true);
        ImGui::TextColored(ImVec4(0.98f, 0.65f, 0.2f, 1.f), "ПОДКЛЮЧЕНИЕ");
        ImGui::SetNextItemWidth(320);
        bool conn = g.connected.load();
        if (conn) ImGui::BeginDisabled();
        if (ImGui::InputText("URI", uri_buf, sizeof(uri_buf))) {
          std::lock_guard<std::mutex> lk(g.cfg_mutex);
          g.uri = uri_buf;
        }
        if (conn) ImGui::EndDisabled();
        ImGui::SameLine();
        if (!g.want_connect.load()) {
          if (ImGui::Button("Подключиться", ImVec2(160, 30))) {
            std::lock_guard<std::mutex> lk(g.cfg_mutex);
            g.uri = uri_buf;
            g.want_connect = true;
          }
        } else {
          if (ImGui::Button("Отключиться", ImVec2(160, 30))) g.want_connect = false;
        }
        ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.98f, 0.65f, 0.2f, 1.f), "ЧАСТОТНЫЕ ПРЕСЕТЫ (как --freq 1/2)");
        if (ImGui::Button("Пресет 1: TX 800 / RX 850")) { g.tx_freq = 800.f; g.rx_freq = 850.f; }
        ImGui::SameLine();
        if (ImGui::Button("Пресет 2: TX 850 / RX 800")) { g.tx_freq = 850.f; g.rx_freq = 800.f; }
        ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.98f, 0.65f, 0.2f, 1.f), "РАДИОТРАКТ");
        float v;
        v = g.rx_freq.load(); if (ImGui::SliderFloat("Частота RX (МГц)", &v, 70.f, 3000.f, "%.2f")) g.rx_freq = v;
        v = g.tx_freq.load(); if (ImGui::SliderFloat("Частота TX (МГц)", &v, 70.f, 3000.f, "%.2f")) g.tx_freq = v;
        v = g.rx_gain.load(); if (ImGui::SliderFloat("Усиление RX (дБ)", &v, 0.f, 70.f, "%.1f")) g.rx_gain = v;
        v = g.tx_gain.load(); if (ImGui::SliderFloat("Усиление TX (дБ)", &v, -89.f, 0.f, "%.1f")) g.tx_gain = v;
        ImGui::EndChild();
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Передатчик")) {
        ImGui::BeginChild("txpage", ImVec2(0, page_h), true);
        ImGui::TextColored(ImVec4(0.98f, 0.65f, 0.2f, 1.f), "СООБЩЕНИЕ И МОДУЛЯЦИЯ");
        ImGui::SetNextItemWidth(420);
        if (ImGui::InputText("Сообщение", msg_buf, sizeof(msg_buf))) {
          std::lock_guard<std::mutex> lk(g.cfg_mutex);
          g.message = msg_buf;
          g.rebuild = true;
        }
        int m = g.mod_qpsk.load();
        if (ImGui::RadioButton("BPSK", &m, 0)) { g.mod_qpsk = 0; g.rebuild = true; }
        ImGui::SameLine();
        if (ImGui::RadioButton("QPSK", &m, 1)) { g.mod_qpsk = 1; g.rebuild = true; }
        int iv;
        iv = g.amplitude.load(); if (ImGui::SliderInt("Амплитуда ЦАП", &iv, 0, 2047)) { g.amplitude = iv; g.rebuild = true; }
        iv = g.sps.load(); if (ImGui::SliderInt("Отсчётов на символ (SPS)", &iv, 2, 32)) {
          g.sps = iv;
          if (g.strobe.load() >= iv) g.strobe = iv - 1;
          g.rebuild = true;
        }
        ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.98f, 0.65f, 0.2f, 1.f), "СВЁРТКА (ФОРМИРОВАНИЕ ИМПУЛЬСОВ)");
        iv = g.tx_h.load(); if (ImGui::SliderInt("Длина ядра h", &iv, 1, 64)) { g.tx_h = iv; g.rebuild = true; }
        float fv = g.tx_h_scale.load(); if (ImGui::SliderFloat("Масштаб ядра", &fv, 0.05f, 2.f, "%.2f")) { g.tx_h_scale = fv; g.rebuild = true; }
        if (ImGui::Button("h = SPS")) { g.tx_h = g.sps.load(); g.rebuild = true; }
        ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.98f, 0.65f, 0.2f, 1.f), "БУФЕРЫ И ТАЙМИНГИ");
        iv = g.blocks.load(); if (ImGui::SliderInt("Блоков в буфере", &iv, 1, 8)) g.blocks = iv;
        iv = g.silence.load(); if (ImGui::SliderInt("Тишина после блока (отсчётов)", &iv, 0, 8000)) g.silence = iv;
        bool t = g.tx_on.load(); if (ImGui::Checkbox("Передача TX активна", &t)) g.tx_on = t;
        if (ImGui::Button("Пересобрать сигнал")) g.rebuild = true;
        ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
        ImGui::Text("Бит: %zu   Символов: %zu   Отсчётов сигнала: %zu",
                    g.n_bits.load(), g.n_syms.load(), g.n_samps.load());
        ImGui::EndChild();
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Приёмник")) {
        ImGui::BeginChild("rxpage", ImVec2(0, page_h), true);
        ImGui::TextColored(ImVec4(0.98f, 0.65f, 0.2f, 1.f), "СОГЛАСОВАННЫЙ ФИЛЬТР (СВЁРТКА)");
        bool r = g.rx_on.load(); if (ImGui::Checkbox("Приём RX активен", &r)) g.rx_on = r;
        int iv = g.rx_h.load(); if (ImGui::SliderInt("Длина ядра h", &iv, 1, 64)) g.rx_h = iv;
        float fv = g.rx_h_scale.load(); if (ImGui::SliderFloat("Масштаб ядра (нормировка)", &fv, 0.01f, 1.f, "%.2f")) g.rx_h_scale = fv;
        ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.98f, 0.65f, 0.2f, 1.f), "ЗАПИСЬ ФАЙЛОВ");
        bool rec = g.record.load(); if (ImGui::Checkbox("Писать .pcm", &rec)) g.record = rec;
        ImGui::TextDisabled("txdata.pcm — отправленный буфер; rxraw.pcm — сырой RX; rxdata.pcm — после фильтра");
        ImGui::EndChild();
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Осциллограф")) {
        std::vector<double> ti, tq, ri, rq;
        {
          std::lock_guard<std::mutex> lk(g.plot_mutex);
          ti = g.tx_i; tq = g.tx_q; ri = g.rx_i; rq = g.rx_q;
        }
        float half = (page_h - 12.f) * 0.5f;
        if (ImPlot::BeginPlot("База TX после свёртки (первые 400 отсчётов)", ImVec2(-1, half))) {
          ImPlot::SetupAxes("Отсчёт", "Амплитуда (норм.)");
          if (!ti.empty()) {
            ImPlot::PlotLine("I", ti.data(), (int)ti.size());
            ImPlot::PlotLine("Q", tq.data(), (int)tq.size());
          }
          ImPlot::EndPlot();
        }
        if (ImPlot::BeginPlot("RX после согласованного фильтра (первые 250 отсчётов)", ImVec2(-1, half))) {
          ImPlot::SetupAxes("Отсчёт", "Амплитуда");
          double lim = g.plot_scale.load();
          ImPlot::SetupAxisLimits(ImAxis_Y1, -lim, lim, ImGuiCond_Always);
          if (!ri.empty()) {
            ImPlot::PlotLine("I", ri.data(), (int)ri.size());
            ImPlot::PlotLine("Q", rq.data(), (int)rq.size());
          }
          ImPlot::EndPlot();
        }
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Созвездие")) {
        ImGui::BeginChild("conplot", ImVec2(-300, page_h), true);
        std::vector<double> ci, cq;
        {
          std::lock_guard<std::mutex> lk(g.plot_mutex);
          ci = g.con_i; cq = g.con_q;
        }
        double lim = g.plot_scale.load();
        if (ImPlot::BeginPlot("Созвездие после фильтра и прореживания", ImVec2(-1, -1), ImPlotFlags_Equal)) {
          ImPlot::SetupAxes("I (Re)", "Q (Im)");
          ImPlot::SetupAxisLimits(ImAxis_X1, -lim, lim, ImGuiCond_Always);
          ImPlot::SetupAxisLimits(ImAxis_Y1, -lim, lim, ImGuiCond_Always);
          double zl[2] = {-lim * 2, lim * 2}, z[2] = {0, 0};
          ImPlot::PlotLine("##x", zl, z, 2);
          ImPlot::PlotLine("##y", z, zl, 2);
          if (!ci.empty()) ImPlot::PlotScatter("Символы", ci.data(), cq.data(), (int)ci.size());
          ImPlot::EndPlot();
        }
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::BeginChild("conctl", ImVec2(0, page_h), true);
        ImGui::TextColored(ImVec4(0.98f, 0.65f, 0.2f, 1.f), "НАСТРОЙКИ ОТОБРАЖЕНИЯ");
        bool d = g.decimate.load(); if (ImGui::Checkbox("Прореживание по SPS", &d)) g.decimate = d;
        int st = g.strobe.load();
        int mx = std::max(0, g.sps.load() - 1);
        if (ImGui::SliderInt("Фаза строба", &st, 0, mx)) g.strobe = st;
        float fv = g.rot_deg.load(); if (ImGui::SliderFloat("Поворот фазы (°)", &fv, -180.f, 180.f, "%.1f")) g.rot_deg = fv;
        fv = g.plot_scale.load(); if (ImGui::SliderFloat("Масштаб осей", &fv, 100.f, 2200.f, "%.0f")) g.plot_scale = fv;
        int iv = g.pts.load(); if (ImGui::SliderInt("Точек на графике", &iv, 100, 4000)) g.pts = iv;
        if (ImGui::Button("Очистить графики", ImVec2(-1, 0))) clear_plots();
        ImGui::EndChild();
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Журнал")) {
        ImGui::BeginChild("logpage", ImVec2(0, page_h), true);
        std::lock_guard<std::mutex> lk(g.log_mutex);
        for (auto &l : g.log) ImGui::TextUnformatted(l.c_str());
        if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4.f) ImGui::SetScrollHereY(1.f);
        ImGui::EndChild();
        ImGui::EndTabItem();
      }
      ImGui::EndTabBar();
    }

    ImGui::SetCursorPosY((float)wh - status_h);
    ImGui::Separator();
    bool conn = g.connected.load();
    ImGui::TextColored(conn ? ImVec4(0.3f, 0.9f, 0.4f, 1.f) : ImVec4(0.9f, 0.3f, 0.3f, 1.f), "●");
    ImGui::SameLine();
    {
      std::lock_guard<std::mutex> lk(g.status_mutex);
      ImGui::Text("%s", g.status.c_str());
    }
    ImGui::SameLine((float)ww - 360.f);
    ImGui::Text("Пик RX: %4d / 2047  |  CFO: %+.2f кГц", g.peak.load(), g.cfo_khz.load());

    ImGui::End();
    ImGui::Render();
    glViewport(0, 0, ww, wh);
    glClearColor(0.10f, 0.10f, 0.12f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(win);
  }

  g.running = false;
  g.want_connect = false;
  if (worker.joinable()) worker.join();
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImPlot::DestroyContext();
  ImGui::DestroyContext();
  glfwDestroyWindow(win);
  glfwTerminate();
  return EXIT_SUCCESS;
}