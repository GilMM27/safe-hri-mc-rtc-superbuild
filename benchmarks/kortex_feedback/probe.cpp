#include <BaseCyclicClientRpc.h>
#include <RouterClient.h>
#include <SessionManager.h>
#include <TransportClientUdp.h>
#include <atomic>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace api = Kinova::Api;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct Sample
{
  Clock::time_point sent;
  std::atomic<long> latency{-1};
  std::atomic<int> error{-1};
};

int main(int argc, char ** argv)
{
  if(argc != 3) return 1;
  const int count = std::stoi(argv[2]);
  if(count < 1) return 1;
  std::string username, password;
  std::getline(std::cin, username);
  std::getline(std::cin, password);
  std::vector<Sample> samples(count);
  api::TransportClientUdp transport;
  api::RouterClient router(&transport, [](api::KError error) { std::cerr << error.toString() << '\n'; });
  transport.connect(argv[1], 10001);
  api::SessionManager manager(&router);
  api::Session::CreateSessionInfo info;
  info.set_username(username);
  info.set_password(password);
  info.set_session_inactivity_timeout(60000);
  info.set_connection_inactivity_timeout(2000);
  manager.CreateSession(info);
  api::BaseCyclic::BaseCyclicClient cyclic(&router);
  auto next = Clock::now();
  for(int i = 0; i < count; ++i)
  {
    while(Clock::now() < next) {}
    const auto now = Clock::now();
    samples[i].sent = now;
    cyclic.RefreshFeedback_callback([&sample = samples[i]](const api::Error & error, const api::BaseCyclic::Feedback &)
    {
      sample.error.store(static_cast<int>(error.error_code()), std::memory_order_relaxed);
      sample.latency.store(std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - sample.sent).count(),
                           std::memory_order_release);
    });
    next += 1ms;
    while(Clock::now() - next > 500us) next += 1ms;
  }
  std::this_thread::sleep_for(200ms);
  manager.CloseSession();
  router.SetActivationStatus(false);
  transport.disconnect();
  std::cout << "tick,interval_us,rtt_us,error\n";
  for(int i = 0; i < count; ++i)
    std::cout << i << ',' << (i ? std::chrono::duration_cast<std::chrono::microseconds>(samples[i].sent - samples[i-1].sent).count() : 0)
              << ',' << samples[i].latency.load(std::memory_order_acquire) << ',' << samples[i].error.load() << '\n';
}
