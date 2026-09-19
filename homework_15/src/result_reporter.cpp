#include "httplib.h"

#include <chrono>
#include <fstream>
#include <iostream>
#include <optional>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

constexpr auto SERVER   = "http://cppmiltech.com.ua";
constexpr auto ENDPOINT = "/api/dz12/results";
constexpr auto STUDENT_ID = "1087";
constexpr auto API_KEY  = "dz12-vX7mK4qT9r2w";
constexpr auto CONTENT_TYPE ="application/json";

constexpr int CONNECT_TIMEOUT_SEC = 2;
constexpr int READ_TIMEOUT_SEC = 2;
constexpr int WRITE_TIMEOUT_SEC = 2;

constexpr int MAX_ATTEMPTS = 5;
const auto RETRY_PAUSE = std::chrono::seconds(1);

enum ExitCode { EXIT_OK = 0, EXIT_INPUT_ERROR = 1};

enum class Outcome {Success, ClientError, Failed};

struct TestResult
{
   std::string testId;
   Outcome outcome;
   int attempts;
   int lastStatus;
};

std::string read_file_to_string(const std::string &path)
{
   std::ifstream ifs(path, std::ios::binary);
   if (!ifs) throw std::runtime_error("Failed to open file: " + path);
   std::ostringstream ss;
   ss << ifs.rdbuf();
   return ss.str();
}

std::optional<std::string> extract_mission(const std::string &filename)
{
   static const std::regex re(R"(simulation_(T\d{2})\.json$)");
   std::smatch m;
   if (std::regex_search(filename, m, re) && m.size() >= 2)
   {
      return m[1].str();
   }
   return std::nullopt;
}

std::string create_json_for_sending(const std::string &testId, const std::string &simulation_body)
{
   std::string result = "{ \"studentId\":\"";
   result += STUDENT_ID;
   result += "\",\"testId\":\"";
   result += testId;
   result += "\",\"simulation\":";
   result += simulation_body;
   result += "}";
   return result;
}

// One test: up to MAX_ATTEMPTS POST attempts, with a pause between attempts.
// Retry only on 503 and on no-response/timeout; on 400/401 — stop immediately.
TestResult post_one_test(httplib::Client &client, const std::string &testId,
                         const std::string &body)
{
   const httplib::Headers headers = {{"x-api-key", API_KEY}};
   const std::string json_for_send = create_json_for_sending(testId, body);
   for (int attempt = 1; attempt <= MAX_ATTEMPTS; ++attempt)
   {
      httplib::Result res = client.Post(ENDPOINT, headers, json_for_send, CONTENT_TYPE);
      if (res)
      {
         if (res->status == 200 || res->status == 201)
         {
            return {testId, Outcome::Success, attempt, res->status};
         }
         if (res->status == 400 || res->status == 401)
         {
            std::cerr << "  HTTP " << res->status << " for " << testId
                      << " - not retrying (error in data or key)\n";
            return {testId, Outcome::ClientError, attempt, res->status};;
         }
         std::cerr << "  HTTP " << res->status << " for " << testId << " - retrying\n";
      }
      else
      {
         std::cerr <<  "  No response (timeout) for " << testId << " - retrying\n";
      }
      if (attempt < MAX_ATTEMPTS)
      {
         std::this_thread::sleep_for(RETRY_PAUSE);
      }
   }
   return {testId, Outcome::Failed, MAX_ATTEMPTS, 0};
}

bool verify_on_server(httplib::Client &client, const std::string &testId)
{
   const httplib::Headers headers = {{"x-api-key", API_KEY}};
   const std::string path = std::string(ENDPOINT) + "/" + testId +"/"+ STUDENT_ID;
   httplib::Result res = client.Get(path, headers);
   return res && res->status == 200;
}

int main(int argc, char* argv[])
{
   if (argc < 2)
   {
      std::cerr << "Usage: " << argv[0] << " <simulation_T01.json> [simulation_T02.json ...]\n";
      return  EXIT_INPUT_ERROR;
   }
   std::string server = SERVER; 
   std::vector<std::string> v_files;
   for (size_t i = 1; i < argc; ++i)
   {
      std::string arg = argv[i];
      if (arg == "--server" && i + 1 < argc)
      {
         server = argv[++i];
         continue;
      }
      v_files.emplace_back(arg);
   }
   httplib::Client client(server);
   client.set_connection_timeout(CONNECT_TIMEOUT_SEC, 0);
   client.set_read_timeout(READ_TIMEOUT_SEC, 0);
   client.set_write_timeout(WRITE_TIMEOUT_SEC, 0);

   std::vector<TestResult> report;
   // Loop over files and POST each
   for (const auto &path : v_files)
   {
      std::string body;
      try
      {
         body = read_file_to_string(path);
      }
      catch (const std::exception &e)
      {
         std::cerr << "Read error: " << e.what() << "\n";
         continue; // skip this file, continue with next
      }
      auto mission = extract_mission(path);
      if (!mission)
      {
         std::cerr << "Unable to determine the mission number for " << path <<"\n";
         continue;
      }
      std::cout << "Sending " << *mission << " (" << path << ")...\n";
      TestResult result = post_one_test(client, *mission, body);
      if (result.outcome == Outcome::Success)
      {
         const bool confirmed  = verify_on_server(client, result.testId);
         std::cout << "  -> HTTP " << result.lastStatus
                   << (confirmed ? ", confirmed via GET\n"
                       : ", GET verification FAILED!\n");
      }
      else
      {
         std::cout << "  -> failure after " << result.attempts << " attempt(s)\n";
      }
      report.push_back(result);
   }
   std::cout << "\n=== Report ===\n";
   std::cout << "test\tstatus\t\tattempts\n";
   for (const auto &r : report)
   {
      const char *status = r.outcome == Outcome::Success    ? "OK"
                        : r.outcome == Outcome::ClientError ? "DATA ERROR"
                                                            : "FAILED";
      std::cout << r.testId << "\t" << status << "\t" << r.attempts << "\n";
   }
   return EXIT_OK;
}