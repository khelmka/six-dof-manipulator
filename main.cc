#include <imgui.h>
#include <imgui_impl_opengl3.h>
#include <imgui_impl_win32.h>

#include <any>
#include <array>
#include <atomic>
#include <barrier>
#include <cmath>
#include <condition_variable>
#include <format>
#include <iostream>
#include <mutex>
#include <osg/AutoTransform>
#include <osg/Geode>
#include <osg/Group>
#include <osg/Light>
#include <osg/LightSource>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/Node>
#include <osg/ShapeDrawable>
#include <osg/Texture2D>
#include <osgDB/ReadFile>
#include <osgGA/TrackballManipulator>
#include <osgViewer/Viewer>
#include <osgViewer/api/Win32/GraphicsWindowWin32>
#include <osgViewer/config/SingleWindow>
#include <queue>
#include <random>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// include after winsock2.h
#include <winsock2.h>

// Sockpp: sockets for TCP server
#include <sockpp/tcp_connector.h>
#include <sockpp/version.h>

// Argh! A minimalist argument handler.
#include <argh.h>

#include "Animation/KeyFrame.h"
#include "Application/ImGuiApplication.h"
#include "Application/ImGuiInitOperation.h"
#include "CoordinateAxis.h"
#include "Event/Event.h"
#include "Event/EventHandler/CentroidEventHandler.h"
#include "Event/EventHandler/EventHandler.h"
#include "Event/EventHandler/KeyFrameEventHandler.h"
#include "Event/EventHandler/RepositionRequestEventHandler.h"
#include "Event/EventHandler/RetargetRequestEventHandler.h"
#include "Event/EventHandler/SolutionRequestEventHandler.h"
#include "Event/EventHandler/ValidationRequestEventHandler.h"
#include "Event/EventQueue.h"
#include "Event/EventType.h"
#include "Event/PositionEvent.h"
#include "Manipulator/DhcTransformations.h"
#include "Manipulator/ManipulatorModel.h"
#include "Manipulator/ManipulatorScene.h"
#include "Manipulator/PhysicalManipulator.h"
#include "Manipulator/Roadmap/RoadmapContext.h"
// #include "Manipulator/Roadmap/RoadmapNodeSequence.h"
#include "Manipulator/Solution.h"
#include "Manipulator/Solver/Solver.h"
#include "Manipulator/Utils.h"
#include "Manipulator/VirtualManipulator.h"
#include "Parallel/JobDescription.h"
#include "Parallel/JobStatus.h"
#include "Parallel/TaskDescription.h"
#include "Parallel/TaskRoadmapCheckCollisions.h"
#include "Parallel/TaskRoadmapComputeForwardKinematics.h"
#include "Parallel/TaskRoadmapComputeLinkCapsules.h"
#include "Parallel/TaskRoadmapNeighborSearch.h"
#include "Parallel/TaskRoadmapNodeGeneration.h"
#include "Parallel/TaskRoadmapValidateNeighbors.h"
#include "Parallel/Utils.h"
#include "Utilities.h"

using namespace std::literals::string_view_literals;
using namespace std::literals::string_literals;
using namespace std::literals::chrono_literals;

std::shared_ptr<ikc::ManipulatorModel> manipulatorModel;

std::shared_ptr<ikc::ManipulatorScene> manipulatorScene;

std::shared_ptr<ikc::VirtualManipulator> virtualManipulator;
std::shared_ptr<ikc::PhysicalManipulator> physicalManipulator;

std::mutex mutex_centroidQueue;
std::queue<std::pair<double, double>> centroidQueue;

ikc::RoadmapContext roadmapContext;

int main(int argc, char** argv) {
  argh::parser cmdl(argc, argv, 1);

  osgViewer::Viewer viewer;
  viewer.setRealizeOperation(new ikc::ImGuiInitOperation);
  viewer.addEventHandler(new ikc::ImGuiApplication);

  manipulatorModel = std::make_shared<ikc::ManipulatorModel>();

  manipulatorScene = std::make_shared<ikc::ManipulatorScene>();
  virtualManipulator = std::make_shared<ikc::VirtualManipulator>(manipulatorScene);
  physicalManipulator = std::make_shared<ikc::PhysicalManipulator>();

  viewer.setSceneData(manipulatorScene->root);

  // Set up standard orbit camera controls
  viewer.setCameraManipulator(new osgGA::OrbitManipulator());
  viewer.getCamera()->setInitialBound(osg::BoundingSphere({0, 0, 0}, 1000.f));

  viewer.apply(new osgViewer::SingleWindow(100, 100, 1200, 800));

  osgViewer::ViewerBase::Windows windows;
  viewer.getWindows(windows, true);
  if (!windows.empty()) {
    windows.front()->setWindowName("Inverse Kinematics Controller");
  }

  viewer.setThreadingModel(osgViewer::Viewer::SingleThreaded);

  viewer.realize();

  // Image Client
  std::jthread tcpImageClientThread;
  if (cmdl["--port"]) {
    tcpImageClientThread = std::jthread([](std::stop_token stop_token) {
      std::cout << "Sample IPv4 TCP echo client for 'sockpp' " << sockpp::SOCKPP_VERSION << '\n' << std::endl;

      std::string host = "127.0.0.1";
      in_port_t port = 8888;

      sockpp::initialize();
      sockpp::tcp_connector conn;

      // 1. Attempt to connect with a 5sec timeout.
      {
        auto res = conn.connect(host, port, 5s);
        while (!res) {
          std::cerr << "Error connecting to server at: '" << host << "':\n\t" << res.error_message() << std::endl;
          res = conn.connect(host, port, 5s);
        }
      }

      std::cout << "Created a connection from " << conn.address() << std::endl;

      // 2. Set a timeout for the responses
      if (auto res = conn.read_timeout(5s); !res) {
        std::cerr << "Error setting timeout on TCP stream: " << res.error_message() << std::endl;
      }

      // 3. send a request for the centroid every 500ms
      const std::chrono::steady_clock::duration timeout = 500ms;

      std::chrono::steady_clock::time_point now, last;
      now = last = std::chrono::steady_clock::now();

      // 4. main tcp client loop
      while (!stop_token.stop_requested()) {
        now = std::chrono::steady_clock::now();

        // send a request for the centroid
        if (now - last > timeout) {
          last = now;

          const char c{'!'};
          if (auto res = conn.write(&c, sizeof(c)); res.is_error()) {
            std::cerr << "Error writing to TCP stream: " << res.error_message() << std::endl;
          } else {
            std::cout << "sent position request to image server" << std::endl;
          }

          // get the response and send to main queue (if valid)
          std::pair<double, double> centroid;  // [x, y]
          if (auto res = conn.read(&centroid, sizeof(centroid)); res.is_error()) {
            std::cerr << "Error reading from TCP stream: " << res.error_message() << std::endl;
          } else {
            centroidQueue.emplace(centroid);
          }
        }
      }

      std::cerr << "Thread exited" << std::endl;
    });
  }

  // Set up the event handlers
  std::unordered_map<ikc::EventType, std::unique_ptr<ikc::EventHandler>> eventHandlers;

  eventHandlers.emplace(ikc::EventType::kCommitCentroid, new ikc::CentroidEventHandler);
  eventHandlers.emplace(ikc::EventType::kCommitKeyFrame, new ikc::KeyFrameEventHandler);

  eventHandlers.emplace(ikc::EventType::kRequestRetarget, new ikc::RetargetRequestEventHandler);
  eventHandlers.emplace(ikc::EventType::kRequestSolution, new ikc::SolutionRequestEventHandler);
  eventHandlers.emplace(ikc::EventType::kRequestValidation, new ikc::ValidationRequestEventHandler);
  eventHandlers.emplace(ikc::EventType::kRequestReposition, new ikc::RepositionRequestEventHandler);

  ikc::utils::pushEvent(ikc::EventType::kRequestReposition);

  // create worker threads
  const auto hc = std::thread::hardware_concurrency();
  std::cout << "std::thread::hardware_concurrency() = " << hc << std::endl;

  // use half but no less than 2 threads
  const auto workerCount = std::max(2u, hc / 2);

  ikc::JobDescription jobDescription;

  // Synchronization
  // https://en.cppreference.com/cpp/thread/condition_variable
  std::condition_variable_any cv_any;
  std::mutex cv_m;

  auto jobStatus = ikc::JobStatus::kWaiting;

  // job starting timestamp
  std::chrono::steady_clock::time_point jobStartTs;

  std::atomic_int sharedTaskIndex;

  std::barrier jobBeginThreadBarrier(
      workerCount, [&cv_any, &cv_m, &jobStatus, &jobStartTs, &jobDescription, &sharedTaskIndex]() {
        sharedTaskIndex.store(0, std::memory_order::relaxed);

        std::cout << "Jobs started:" << std::endl;
        if (auto it = ikc::jobTypeNameMapping.find(jobDescription.jobType); it != ikc::jobTypeNameMapping.end()) {
          std::cout << it->second << std::endl;
        }

        jobStartTs = std::chrono::steady_clock::now();
      });

  std::barrier jobIdleThreadBarrier(workerCount, [&cv_any, &cv_m, &jobStatus, &jobStartTs, &jobDescription]() {
    {
      std::lock_guard<std::mutex> lk(cv_m);
      jobStatus = ikc::JobStatus::kWaiting;
    }

    const auto now = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - jobStartTs);

    std::cout << "Jobs ended: (" << elapsed << ')' << std::endl;
    if (auto it = ikc::jobTypeNameMapping.find(jobDescription.jobType); it != ikc::jobTypeNameMapping.end()) {
      std::cout << it->second << std::endl;
    }

    if (jobDescription.jobType == ikc::JobType::kRoadmapNeighborSearch) {
      for (auto& neighborSet : roadmapContext.sharedRoadmapNodeNeighborSetArray) {
        std::cout << "---------" << std::endl;
        for (auto& node : neighborSet.nodes) {
          if (node == roadmapContext.sharedRoadmapNodeArray.cend()) {
            // std::cout << "sentinel" << std::endl;
          } else {
            std::cout << std::distance(roadmapContext.sharedRoadmapNodeArray.cbegin(), node) << std::endl;
          }
        }
      }
    }
  });

  std::vector<std::jthread> workers;

  roadmapContext.obstacles.emplace_back(osg::Vec3(10, 10, 10), osg::Vec3(100, 100, 10), 35.f);
  roadmapContext.obstacles.emplace_back(osg::Vec3(10, 10, 10), osg::Vec3(100, 100, 10), 35.f);
  roadmapContext.obstacles.emplace_back(osg::Vec3(10, 10, 10), osg::Vec3(100, 100, 10), 35.f);
  roadmapContext.obstacles.emplace_back(osg::Vec3(10, 10, 10), osg::Vec3(100, 100, 10), 35.f);
  roadmapContext.obstacles.emplace_back(osg::Vec3(10, 10, 10), osg::Vec3(100, 100, 10), 35.f);

  for (int i{}; i < workerCount; i++) {
    workers.emplace_back(
        [&jobDescription, &jobBeginThreadBarrier, &jobIdleThreadBarrier, &cv_any, &cv_m, &jobStatus, &roadmapContext](
            std::stop_token stoken, std::atomic_int& sharedTaskIndex) {
          while (!stoken.stop_requested()) {
            // wait for a job status changed or stop request
            const bool success = [&cv_any, &cv_m, &stoken, &jobStatus]() {
              std::unique_lock lk(cv_m);
              return cv_any.wait(lk, stoken, [&jobStatus]() { return jobStatus == ikc::JobStatus::kInProgress; });
            }();

            if (success) {
              jobBeginThreadBarrier.arrive_and_wait();
            } else {
              jobBeginThreadBarrier.arrive_and_drop();
              jobIdleThreadBarrier.arrive_and_drop();
              return;
            }

            switch (jobDescription.jobType) {
              case ikc::JobType::kRoadmapNodeGeneration: {
                auto taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                while (std::cmp_less(taskIndex, roadmapContext.kTaskCount)) {
                  auto& task = jobDescription.tasks.at(taskIndex);
                  ikc::taskRoadmapNodeGeneration(&task, &roadmapContext);
                  taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                }
                break;
              }
              case ikc::JobType::kRoadmapComputeForwardKinematics: {
                auto taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                while (std::cmp_less(taskIndex, roadmapContext.kTaskCount)) {
                  auto& task = jobDescription.tasks.at(taskIndex);
                  ikc::taskRoadmapComputeForwardKinematics(&task, &roadmapContext);
                  taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                }
                break;
              }
              case ikc::JobType::kRoadmapComputeLinkCapsules: {
                auto taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                while (std::cmp_less(taskIndex, roadmapContext.kTaskCount)) {
                  auto& task = jobDescription.tasks.at(taskIndex);
                  ikc::taskRoadmapComputeLinkCapsule(&task, &roadmapContext);
                  taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                }
                break;
              }
              case ikc::JobType::kRoadmapCheckCollisions: {
                auto taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                while (std::cmp_less(taskIndex, roadmapContext.kTaskCount)) {
                  auto& task = jobDescription.tasks.at(taskIndex);
                  ikc::taskRoadmapCheckCollisions(&task, &roadmapContext);
                  taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                }
                break;
              }
              case ikc::JobType::kRoadmapNeighborSearch: {
                auto taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                while (std::cmp_less(taskIndex, roadmapContext.kTaskCount)) {
                  auto& task = jobDescription.tasks.at(taskIndex);
                  ikc::taskRoadmapNeighborSearch(&task, &roadmapContext);
                  taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                }
                break;
              }
              case ikc::JobType::kRoadmapValidateNeighbors: {
                auto taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                while (std::cmp_less(taskIndex, roadmapContext.kTaskCount)) {
                  auto& task = jobDescription.tasks.at(taskIndex);
                  ikc::taskRoadmapValidateNeighbors(&task, &roadmapContext);
                  taskIndex = sharedTaskIndex.fetch_add(1, std::memory_order::relaxed);
                }
                break;
              }
              default: {
                using underlying = typename std::underlying_type<ikc::JobType>::type;
                auto message = std::format("Unhandled JobType: {}", static_cast<underlying>(jobDescription.jobType));
                throw std::runtime_error(message);
              }
            }

            // wait for synchronization among the threads
            jobIdleThreadBarrier.arrive_and_wait();
          }
        },
        std::ref(sharedTaskIndex));
  }

  while (!viewer.done()) {
    // process pending keyframes (if any). may produce events
    if (!manipulatorModel->keyframeQueue.empty()) {
      const auto now = std::chrono::steady_clock::now();

      auto& keyframe = manipulatorModel->keyframeQueue.top();
      if (keyframe.timepoint > now) {
        break;
      }

      ikc::utils::pushEvent(ikc::EventType::kCommitKeyFrame, keyframe.jointAngles);
      ikc::utils::pushEvent(ikc::EventType::kRequestReposition);

      manipulatorModel->keyframeQueue.pop();
    }

    // process pending centroids from image server (if any). may produce events
    do {
      std::lock_guard<std::mutex> lock(mutex_centroidQueue);
      if (centroidQueue.empty()) {
        break;
      }

      const auto& [x, y] = centroidQueue.front();
      centroidQueue.pop();

      if (std::isnan(x) || std::isnan(y)) {
        std::cout << "Received invalid coordinates. Ignoring." << std::endl;
      } else {
        std::cout << std::format("Received ({0:0.3f}, {1:0.3f})", x, y) << std::endl;
      }
    } while (false);

    // process events (if any)
    try {
      std::scoped_lock<std::mutex> lock(ikc::eventQueueMutex);

      while (!ikc::eventQueue.empty()) {
        const auto event = std::move(ikc::eventQueue.front());
        ikc::eventQueue.pop();

        if (auto it = eventHandlers.find(event.type); it != eventHandlers.end()) {
          [[maybe_unused]] const auto& [type, handler] = *it;
          if (const auto success = handler->handleEvent(event); success) {
            continue;
          }
        }

        switch (event.type) {
          case ikc::EventType::kRequestRoadmapConfigurations: {
            jobDescription = ikc::utils::getJobDescription(roadmapContext.kWorkspaceSize, roadmapContext.kTaskCount);
            jobDescription.jobType = ikc::JobType::kRoadmapNodeGeneration;

            // begin worker threads
            {
              std::lock_guard<std::mutex> lk(cv_m);
              jobStatus = ikc::JobStatus::kInProgress;
            }

            cv_any.notify_all();
            break;
          }
          case ikc::EventType::kRequestRoadmapComputeForwardKinematics: {
            jobDescription = ikc::utils::getJobDescription(roadmapContext.kWorkspaceSize, roadmapContext.kTaskCount);
            jobDescription.jobType = ikc::JobType::kRoadmapComputeForwardKinematics;

            // begin worker threads
            {
              std::lock_guard<std::mutex> lk(cv_m);
              jobStatus = ikc::JobStatus::kInProgress;
            }

            cv_any.notify_all();
            break;
          }
          case ikc::EventType::kReuqestRoadmapComputeLinkCapsules: {
            jobDescription = ikc::utils::getJobDescription(roadmapContext.kWorkspaceSize, roadmapContext.kTaskCount);
            jobDescription.jobType = ikc::JobType::kRoadmapComputeLinkCapsules;

            // begin worker threads
            {
              std::lock_guard<std::mutex> lk(cv_m);
              jobStatus = ikc::JobStatus::kInProgress;
            }

            cv_any.notify_all();
            break;
          }
          case ikc::EventType::kRequestRoadmapCollisionCheck: {
            jobDescription = ikc::utils::getJobDescription(roadmapContext.kWorkspaceSize, roadmapContext.kTaskCount);
            jobDescription.jobType = ikc::JobType::kRoadmapCheckCollisions;

            // begin worker threads
            {
              std::lock_guard<std::mutex> lk(cv_m);
              jobStatus = ikc::JobStatus::kInProgress;
            }

            cv_any.notify_all();
            break;
          }
          case ikc::EventType::kRequestRoadmapNeighborSearch: {
            jobDescription = ikc::utils::getJobDescription(roadmapContext.kWorkspaceSize, roadmapContext.kTaskCount);
            jobDescription.jobType = ikc::JobType::kRoadmapNeighborSearch;

            // begin worker threads
            {
              std::lock_guard<std::mutex> lk(cv_m);
              jobStatus = ikc::JobStatus::kInProgress;
            }

            cv_any.notify_all();
            break;
          }
          case ikc::EventType::kRequestRoadmapValidateNeighbors: {
            // eg. create a bunch of nodes using lerp
            // (1 - a) * p + a * q;

            break;
          }
          case ikc::EventType::kRequestRoadmapNodes: {
            // Serial only: A* algorithm
            ikc::RoadmapNode node1;
            auto temp1 = {0, 0, 0, 0, 0};
            std::copy(temp1.begin(), temp1.end(), node1.q.begin());
            
            ikc::RoadmapNode node2;
            auto temp2 = {45, 90, 90, 0, 0};
            std::copy(temp2.begin(), temp2.end(), node2.q.begin());
            
            // ikc::createRoadmapNodeSequence(&node1, &node2, &roadmapContext);

            break;
          }
        }
      }

      std::this_thread::yield();
    } catch (std::system_error e) {
      std::cerr << e.what() << std::endl;
    }

    viewer.frame();
  }

  return EXIT_SUCCESS;
}