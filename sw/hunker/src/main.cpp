#include "common.h"

#include <sys/mman.h>
#include <sys/resource.h>

std::shared_ptr<RobotNode> g_myRobotNode = nullptr;

int main(int argc, char *argv[])
{
    // Lock all of this process's memory in RAM, now and future (thread stacks, heap, the
    // program and its libraries), so the control thread can never stall on a page being read
    // back from the SD card. Without it, the first cycle after a boot took 173 ms (2026-12-13):
    // control code first touched while boot was still loading the card. Costs ~200 MB of the
    // 16 GB (mostly 8 MB thread stacks) and a little start-up time to read the libraries in.
    // Needs LimitMEMLOCK=infinity in hunker.service (the default limit is 8 MB). On failure
    // the program still runs, unlocked, and logs it below.
    const int lockRc = mlockall(MCL_CURRENT | MCL_FUTURE);
    const int lockErrno = errno;
    rlimit memlock{};
    getrlimit(RLIMIT_MEMLOCK, &memlock);

    // rclcpp::init() installs rclcpp's own SIGINT/SIGTERM handler, which only asks spin()
    // to return. All cleanup happens below, in normal code, after spin() has returned and
    // no callback can be running.
    //
    // (Before 2026-11-15 a custom handler destroyed the node from inside the signal
    // handler, while spin() could still be using it, and main() then called
    // emergencyStop() through the null pointer: SIGSEGV on every Ctrl-C.)
    rclcpp::init(argc, argv);
    g_myRobotNode = std::make_shared<RobotNode>();
    if (lockRc == 0)
    {
        g_myRobotNode->writeLog("Memory locked in RAM (mlockall)");
    }
    else
    {
        g_myRobotNode->writeLog("WARNING: mlockall failed (%s, memlock limit %s): memory NOT locked; "
                                "set LimitMEMLOCK=infinity in hunker.service",
                                std::strerror(lockErrno),
                                memlock.rlim_cur == RLIM_INFINITY ? "unlimited"
                                    : (std::to_string(memlock.rlim_cur / 1024) + " KB").c_str());
    }
    g_myRobotNode->init();

    rclcpp::spin(g_myRobotNode);

    g_myRobotNode->writeLog("Shutting down...");
    {
        std::lock_guard<PiMutex> lock(g_myRobotNode->stateMutex());
        g_myRobotNode->emergencyStop();
    }
    // Let the control thread send a few cycles of "disabled" heartbeats, then stop it. It must
    // stop before g_myRobotNode is reset, since the control code uses g_myRobotNode.
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    g_myRobotNode->stopControlLoop();

    // Destroying the node destroys BalanceDrive, which sends the "all disabled" CAN
    // heartbeat, and MyGpio, which turns the enable lamp off and releases the lights.
    g_myRobotNode.reset();

    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
    return 0;
}
