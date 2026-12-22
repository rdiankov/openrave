// Regression test: the qtosg viewer must not destroy a body that was removed from the environment
// while another thread holds the environment lock.
//
// A worker thread adds a body, lets the viewer create its render item, then removes the body and
// keeps the environment locked for a while, the way a long running planner does. The worker drops
// its own reference, so the viewer holds the last ones. A probe stored as user data on the body
// checks, while the body is being destroyed, whether some other thread holds the environment lock.
//
// A second scenario removes a drawn body and keeps modifying and destroying it without the lock, while the published
// bodies still list it, and checks that the viewer does not crash by reloading the removed body.
//
// Needs a display, run with: xvfb-run -a ./test_qtosgrave_removedbody
// Exits with 0 when every body was destroyed safely, 1 otherwise.

#include <openrave-core.h>

#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>

using namespace OpenRAVE;

namespace {

std::atomic<int> s_numDestroyed(0);
std::atomic<int> s_numDestroyedUnderOtherThreadLock(0);

/// Destroyed together with the body it is attached to.
class DestructionProbe : public UserData
{
public:
    explicit DestructionProbe(EnvironmentMutex& mutex) : _mutex(mutex) {
    }
    ~DestructionProbe() override {
        ++s_numDestroyed;
        // The environment mutex is recursive, so this only fails when another thread holds it.
        if( _mutex.try_lock() ) {
            _mutex.unlock();
        }
        else {
            ++s_numDestroyedUnderOtherThreadLock;
        }
    }
private:
    EnvironmentMutex& _mutex;
};

void RunScenario(EnvironmentBasePtr penv, int numIterations)
{
    const std::chrono::milliseconds viewerUpdateWait(300);
    for(int iteration = 0; iteration < numIterations; ++iteration) {
        KinBodyPtr pbody = RaveCreateKinBody(penv, "");
        {
            EnvironmentLock lock(penv->GetMutex());
            std::vector<AABB> vaabbs(1, AABB(Vector(0, 0, 0), Vector(0.1, 0.1, 0.1)));
            pbody->InitFromBoxes(vaabbs, true);
            pbody->SetName("box" + std::to_string(iteration));
            penv->Add(pbody, IAM_AllowRenaming);
            penv->UpdatePublishedBodies();
        }
        // Let the viewer publish the body and create its render item.
        std::this_thread::sleep_for(viewerUpdateWait);

        {
            EnvironmentLock lock(penv->GetMutex());
            pbody->SetUserData("destructionprobe", UserDataPtr(new DestructionProbe(penv->GetMutex())));
            penv->Remove(pbody);
            penv->UpdatePublishedBodies();
            pbody.reset();
            // Keep the environment busy while the viewer updates and drops its references.
            std::this_thread::sleep_for(viewerUpdateWait);
        }
        // Give the viewer a chance to lock the environment and release whatever it deferred.
        std::this_thread::sleep_for(viewerUpdateWait);
    }
}

/// Holds the environment lock almost all the time, with short gaps, like the threads of a busy simulation.
/// The viewer then mostly fails to refresh the published bodies, so they keep listing removed bodies,
/// while its blocking locks still get through in the gaps.
void RunBusyLocker(EnvironmentBasePtr penv, const std::atomic<bool>& bStop)
{
    while( !bStop ) {
        {
            EnvironmentLock lock(penv->GetMutex());
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
        std::this_thread::sleep_for(std::chrono::microseconds(50));
    }
}

/// Removes a drawn body, then modifies and destroys it without the environment lock, which is allowed since it is no longer in the environment.
/// Each draw change makes the viewer reload the item, and the viewer must not read the removed body while doing so.
void RunReloadRemovedBodyScenario(EnvironmentBasePtr penv, int numIterations)
{
    const std::chrono::milliseconds viewerUpdateWait(300);
    const std::vector<AABB> vaabbs(1, AABB(Vector(0, 0, 0), Vector(0.1, 0.1, 0.1)));
    for(int iteration = 0; iteration < numIterations; ++iteration) {
        KinBodyPtr pbody = RaveCreateKinBody(penv, "");
        {
            EnvironmentLock lock(penv->GetMutex());
            pbody->InitFromBoxes(vaabbs, true);
            pbody->SetName("reloadbox" + std::to_string(iteration));
            penv->Add(pbody, IAM_AllowRenaming);
            penv->UpdatePublishedBodies();
        }
        // Let the viewer publish the body and create its render item.
        std::this_thread::sleep_for(viewerUpdateWait);

        std::atomic<bool> bStopLocker(false);
        std::thread locker(RunBusyLocker, penv, std::cref(bStopLocker));
        {
            // Deliberately do not update the published bodies, so the viewer keeps seeing the removed body.
            EnvironmentLock lock(penv->GetMutex());
            penv->Remove(pbody);
        }
        const std::chrono::steady_clock::time_point endTime = std::chrono::steady_clock::now() + viewerUpdateWait;
        bool bVisible = true;
        while( std::chrono::steady_clock::now() < endTime ) {
            bVisible = !bVisible;
            pbody->SetVisible(bVisible);
            pbody->Destroy();
            pbody->InitFromBoxes(vaabbs, bVisible);
        }
        bStopLocker = true;
        locker.join();
        {
            EnvironmentLock lock(penv->GetMutex());
            penv->UpdatePublishedBodies();
        }
        std::this_thread::sleep_for(viewerUpdateWait);
    }
}

void RunScenarios(EnvironmentBasePtr penv, ViewerBasePtr pviewer, int numIterations)
{
    RunScenario(penv, numIterations);
    RunReloadRemovedBodyScenario(penv, numIterations);
    pviewer->quitmainloop();
}

} // namespace

int main(int argc, char** argv)
{
    const int numIterations = argc > 1 ? std::atoi(argv[1]) : 10;
    RaveInitialize(true);
    EnvironmentBasePtr penv = RaveCreateEnvironment();
    ViewerBasePtr pviewer = RaveCreateViewer(penv, "qtosg");
    if( !pviewer ) {
        std::cerr << "failed to create the qtosg viewer" << std::endl;
        return 2;
    }
    penv->Add(pviewer, IAM_AllowRenaming);

    std::thread worker(RunScenarios, penv, pviewer, numIterations);
    pviewer->main(true);
    worker.join();

    penv->Destroy();
    pviewer.reset();
    penv.reset();
    RaveDestroy();

    std::cout << "destroyed " << s_numDestroyed << "/" << numIterations << " bodies, "
              << s_numDestroyedUnderOtherThreadLock << " while another thread held the environment lock" << std::endl;
    return (s_numDestroyed == numIterations && s_numDestroyedUnderOtherThreadLock == 0) ? 0 : 1;
}
