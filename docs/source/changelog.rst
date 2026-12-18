.. _changelog:

ChangeLog
#########

Version 0.176.9
===============

- Python helpers, examples, docs and tests: look up enum members through ``enum_to_dict`` instead of the Boost.Python-only ``names`` / ``values`` attributes, so they work with stock pybind11 enums as well.

Version 0.176.8
===============

- ``openravepy_ext``: ``enum_to_dict`` returns only the enum members keyed by name (``__members__`` with pybind11, ``names`` with Boost.Python) instead of every non-dunder attribute of the enum type, and ``_tuple2enum`` no longer requires the Boost.Python-only ``values`` attribute, so unpickling enums such as ``IkParameterizationType`` works with pybind11 bindings.

Version 0.176.7
===============

- ``InverseKinematicsModel``: use the ik type name (e.g. ``Transform6D``) instead of ``str()`` of the pybind11 enum (``IkParameterizationType.Transform6D``) in the ikfast solver name and the source, library and stats file names, so existing solver caches are found again.

Version 0.176.6
===============

- JSON downloader: an http 200 response with an html Content-Type (such as a web application fallback page) is treated like a missing resource instead of being parsed as document data.
- JSON downloader: a downloaded msgpack document with trailing bytes after the first object is rejected.
- Add ``MsgPack::ParseMsgPack(d, data, size, offset)``, which reports where the first object ends.
- ``ExtractOne`` and ``ExtractFirst`` throw ``ORE_InvalidArguments`` when the document is not an object, like ``ExtractAll``, instead of hitting a rapidjson assert.

Version 0.176.5
===============

- fclrave: fix a crash on the next collision check after ``env.Reset()`` or after cloning into an existing environment. The cached collision managers are now cleared when the environment is destroyed, and the old collision objects of a body are unregistered from the manager before its cache entry is replaced.

Version 0.176.4
===============

- qtosgrave: fix the HUD label text being stretched or squeezed after the viewer is resized.

Version 0.176.3
===============

- ``RobotBase::Clone`` copies the infos of each connected body instead of sharing them with the original robot.

Version 0.176.2
===============

- openravepy: ``env.Lock(timeout)`` releases the GIL while waiting for the environment after spinning up to 2ms with the GIL, same as ``env.Lock()``. Previously it kept the GIL, so a thread holding the environment and needing the GIL could not release it until the timeout, and other Python threads were blocked meanwhile.

Version 0.176.1
===============

- Speed up ``KinBody::Release`` and removing a grabbed body from the environment when the grabber holds many bodies. The grab is looked up by environment body index instead of scanning all grabs, and the grabber's attached body list is searched without locking every entry.

Version 0.176.0
===============

- Add ``doesContainerBaseProvideSupport`` to cage geometry info (default true). When false, the cage base does not support placed objects and only the inner obstacles do, e.g. for sawhorse containers.

Version 0.175.2
===============

- qtosgrave: render frames on demand at the display refresh instead of continuously on a 10ms timer. A redraw is requested when bodies, figures, the camera, the viewport or the UI change, and while camera animations play.
- qtosgrave: skip re-applying link transforms for bodies whose state did not change, avoiding dirtying bounds up to the scene root every update.
- qtosgrave: reuse the published body state buffers across updates, and only apply the viewport when the widget size changes.

Version 0.175.1
===============

- qtosgrave: bake each geometry's offset in its link into its vertices instead of keeping a MatrixTransform per geometry, and share identical state sets across geometries. This roughly halves the matrix transforms and cuts the state graphs that cull has to process every frame.

Version 0.175.0
===============

- Add EnvironmentBase::SyncPublishedBodies, which updates a caller-owned copy of the published bodies and only copies the states whose body or update stamp changed since the previous call. GetPublishedBodies is unchanged and still copies every state.

Version 0.174.8
===============

- Stepping the simulation no longer re-applies the pose of grabbed bodies that did not move. Previously every simulation step incremented the update stamp of every grabbed body (and its own grabbed bodies), so anything tracking update stamps treated them as changed on every step.

Version 0.174.7
===============

- KinBody::SetDOFValues no longer calls GetDOFValues when the given values cover every dof and contain no NaN.

Version 0.174.6
===============

- Don't rewrite all pybind exceptions as RuntimeError

Version 0.174.5
===============

- Skip plugin-directory entries whose name does not end in the plugin extension before stat'ing them.
- ``_LoadPluginsFromPath`` honours its ``recurse`` flag; plugin discovery at startup passes ``true``, so subdirectories of a plugin directory are scanned as before.

Version 0.174.4
===============

- Associate cached BodyState objects with the body they represent, and only cache their capacity so long as they track the same body to avoid retaining stale buffer capacity.

Version 0.174.3
===============

- KinBody::ExtractInfo and KinBody::UpdateFromKinBodyInfo no longer teleport the whole grabbed sub-tree to the origin and back, and no longer call the Prop_LinkTransforms callbacks, for the temporary pose they use to compare link transforms.

Version 0.174.2
===============

- Reduce logging level for file loading.

Version 0.174.1
===============

- Keep internal cache of robot bodies so that GetRobots is O(robots) not O(bodies)

Version 0.174.0
===============

- Add EnvironmentBase::GetBodiesWithReadableInterface, which uses a cache of bodies keyed by their non-null readable interfaces so that looking up bodies by readable interface no longer scales with the number of bodies in the environment.

Version 0.173.2
===============

- Expose PyGrabbedInfo from openravepy_int.h

Version 0.173.1
===============

- Fix a problem that active-link mask in FCL collision manager is not refreshed when tracked FCLKinBodyInfo is swapped.

Version 0.173.0
===============

- Require that readable interface lookup is now case-sensitive to allow switching to a faster container type

Version 0.172.0
===============

- Add MapBodies API for mapping functions across all bodies in the environment directly, without creating temporaries via GetBodies

Version 0.171.0
===============

- Add RaveRegisterDefaultJSONReader to allow users to register a default fallback JSON reader if no specific reader is registered via RaveRegisterJSONReader

Version 0.170.0
===============

- Fix type stub of Python binding

Version 0.169.1
===============

- Scale connected body transform before serializing to JSON.

Version 0.169.0
===============

- Add virtual destructor for PyIkFailureAccumulatorBase.

Version 0.168.5
===============

- Reduce and delay preallocation of buffer region for JSON loading and parabolic smoother to reduce overall memory footprint.

Version 0.168.4
===============

- Add support for serialization and deserialization of std::vector<bool> for openravejson.

Version 0.168.3
===============

- Expose `KinBody::GetDependencyOrderedJointsAll()` to python bindings.

Version 0.168.2
===============

- Fix bug with not preservering `grippername` when regrabbing.
- Fix bug with copying `grabbedUserData` in `GrabbedInfo` in python.

Version 0.168.1
===============

- Reordered classes declaration order to comply https://pybind11.readthedocs.io/en/stable/advanced/misc.html#avoiding-c-types-in-docstrings , which is required for pybind11-stubgen.

Version 0.168.0
===============

- Introduce friction to kinbody geometry.
- Add support for using per-object frictions in ODE plugin.
- Enable friction model by default in ODE plugin.
- Split ERP and CFM to to the ones for joint constraints and the ones for contact constraints (`erp`/`cfm` and `contactErp`/`contactCfm` respectively)

Version 0.167.12
===============

- Guard list of plugins with mutex also when reading

Version 0.167.11
===============

- Add copy/deepcopy python implementations to KinBodyInfo and RobotBaseInfo

Version 0.167.10
===============

- Fix timing of SetTransform inside `KinBody::InitFromKinBodyInfo` to prevent miscalculation of base link transform

Version 0.167.9
===============

- Fix issue when calling ExtractOne where a body without a transform referencing a body _with_ a transform would instead be transformed to the origin

Version 0.167.8
===============

- Change regular expression implementation from pcrecpp to std::regex

Version 0.167.7
===============

- Add support for `CheckCollision(link, link, report)` pybind interface back. It was unexpectedly removed in Version 0.167.2

Version 0.167.6
===============

- Optimize `ReadKinBodyURI` and `LoadURI` by passing `#bodyid` to URL to download a single body from a scene that has multiple bodies via http.

Version 0.167.5
===============

- Add OPT_ENVIRONMENT_RECURSIVE_LOCK_WITH_GIL_CHECK to enable a Environment mutex that can predict potential deadlocks between Environment lock and GIL.

Version 0.167.4
===============

- Revive robust hash computation logic at the `serialize` -> `DigestHash` migration.

Version 0.167.3
===============

- Optimize link checkCollision not to synchronize unnecessary links.

Version 0.167.2
===============

- Fix ODE ray collision checking where `CheckCollision` always returned false when the `CO_RayAnyHit` option was not set.
- Add support for `CheckCollision(ray, link, report)` pybind interface.

Version 0.167.1
===============

- Avoid N^2 loops in UpdateFromInfo.

Version 0.167.0
===============

- Add `EnvironmentLoadContext` to the environment Load/Read methods to allow previously loaded files to be re-used, hence speeding up the load.

Version 0.166.1
===============

- Add missing enum to `PlannerStatusCode` python binding

Version 0.166.0
===============

- Ass support for `GetBodiesMatchingFilter`.
- Allow fetching only bodies that have a certain readable.

Version 0.165.0
===============

- Replace `serialize` used for hashing with `DigestHash`.

Version 0.164.0
===============

- Add member `_grippername` to GrabbedInfo and Grabbed.

Version 0.163.3
===============

- Apply `fUnitScale` to applicable values when serializing KinBody to JSON.

Version 0.163.2
===============

- Do not set the 4th element of _vDiffuseColor to 1 when initializing KinBody.

Version 0.163.1
===============

- Fix AddGripperInfo with removeduplicate=True did not remove duplicated gripperInfo.

Version 0.163.0
===============

- Make classes in openravepy_int.so defined in the installed headers visible.

Version 0.162.1
===============

- Apply ramp acceleration modification the same way as is done in `SegmentFeasible2` when initializing an input trajectory that is quadratic.

Version 0.162.0
===============

- Add combined SetTransformAndVelocity method to reduce _UpdateGrabbedBodies calls

Version 0.161.3
===============

- Fix for not respecting mustresolveuri in the json reader for invalid URIs.

Version 0.161.2
===============

- Handle missing URIs when using CURL for loading JSON scenes.

Version 0.161.1
===============

- Expose toAttributeList from openravepy library.

Version 0.161.0
===============

- Remove the code for back electromotive force from torque limit calculation APIs.
- Add common utility function for torque limit calculation.

Version 0.160.0
===============

- Add new functions for AddKinBody/AddRobot to specify an exact environmentBodyIndex.
- Use std::unique_lock instead of std::scoped_lock. Remove boost recursive mutex.

Version 0.159.1
===============

- Fix the problem that connected body resolved joint names that are empty are not skipped in `_UpdateConnectedBodyInfo`.
- Fix the problem that `CompareTransform` does not consider the quaternions `quat` and `-quat` to be the same rotation.
- Fix wrong ComputeInverseDynamics for Prismatic joint.

Version 0.159.0
===============

- Add HasReadableInterface API to minimize copying when using python bindings
- Make the connected body's joint properties (such as velocity/acceleration limits) persistent by always keeping the connected body's `_info` up to date.

Version 0.158.1
===============

- Set OPENRAVE_STD_SCOPED_LOCK and OPENRAVE_STD_STRING_VIEW by config.h (avoid cplusplus in openrave.h)

Version 0.158.0
===============

- Fix bug of `_listNonColidingLinksWhenGrabbed` asymmetricity which might cause false positive/negative self collision checking and might make it less deterministic.
  - Store the link pair for grabbed-grabber collision in `Grabbed` class.
  - Store the link pair for inter-grabbed collision in `KinBody` class.

Version 0.157.2
===============

- Add an interface to allow users to set `NeighborStateOptions` for jitterers to supply to their `_neighstatefn` calls, which affects how neighbor configurations are computed.

Version 0.157.1
===============

- Exclude disabled and virtual links from manipulator child links AABB computation that is used for manipulator speed/acceleration computation in trajectory post-processing.

Version 0.157.0
===============

- Add `KinBody::GetDirectlyAttachedBodies`
- Create a default `JSONReadable` for rapidjson::Document deserialization

Version 0.156.1
===============

- Fix with grabbedInfo not getting correctly updated when loading a partial environment.

Version 0.156.0
===============

- Speed up environment loading for big scenes with lots of static links.
- Deprecate restoring of grabbed bodies by `KinBodyStateSaver` from one env to another env since it's hard to restore any kind of bodies into different env. Instead, use the dedicated private API in `Environment::_Clone`.
- Remove unnecessary APIs about `CheckGrabbedInfo` and `InvalidateListNonCollidingLinks`.
- Add python enum for `GICR_UserDataNotMatch`

Version 0.155.0
===============

- Add virtual destructors

Version 0.154.0
===============

- Fix the bug that `KinBodyStateSaver` cannot restore the `_listNonCollidingIsValid`, `_listNonCollidingLinksWhenGrabbed`, and `_setGrabberLinkIndicesToIgnore` in `Grabbed`.
- Resolve cyclic relationship between `KinBodyStateSaver` and `Grabbed` by eliminating `Save_GrabbedBodies` from `ComputeListNonCollidingLinks`.

Version 0.153.0
===============

- Lazily calculate `_vAllPairsShortestPaths` on kinematics bodies to reduce overhead for bodies that do not make use of kinematics

Version 0.152.0
===============

- Fix typo which prevented from proper state restoring for `KinBodyStateSaverRef`.
- Use the same utility function between `KinBodyStateSaver` and `KinBodyStateSaverRef` to share the same bug fixes in the past for `Save_GrabbedBodies`.
- Fix the bug which prevented from `KinBodyStateSaver/KinBodyStateSaverRef` retoring `_listNonCollidingLinksWhenGrabbed` for grabbed bodies.

Version 0.151.3
===============

- Remove grabbed body from other grabbed bodies when `ReleaseAllWithLink` is called, as other API such as `Release`.
- Fix `ResetGrabbed` not to unexpectedly change the internal states.

Version 0.151.2
===============

- Support sensorgeometry field of ST_Force6D in PyAttachedSensorInfo
- Viewer shutdown deadlock for openravepy

Version 0.151.1
===============

- Fix: when loading environment from `{"referenceUri": "uri", "bodies": [...]}`, body infos were merged instead of overwritten.

Version 0.151.0
===============

- Optimize ResetGrabbed to avoid detaching/reattaching bodies that are still grabbed with the new grab infos
- Change the internal storage for grab records in kinbodies to use unordered maps instead of vectors
- The function KinBody::GetGrabbedBody(int) has been removed, as grab information orderig is no longer contiguous/stable

Version 0.150.0
===============

- Change AddLinkGeomCollision API to accept geomname.

Version 0.149.1
===============

- Fix `FindFirstMatchingLinkIndex` and `FindSecondMatchingLinkIndex` in `CollisionPairInfo`
- Set jitterer's `_busebiasing` flag to `false` in the beginning when receiving `SetManipulatorBias` command. The flag will be set to `true` after confirming that the requested manipulator exists and `vbiasdirection` is non-zero. This is because when the provided `vbiasdirection` is a zero vector, the intention is most likely to not use biasing.

Version 0.149.0
===============

- Add new geometry types "Prism" and "Capsule"

Version 0.148.1
===============

- Allow initializing bounding box types from different types.
- Update ikfast to use newer version of sympy.
- Relax mpmath eps so that polyroots converge better.
  
Version 0.148.0
===============

- Fix treating PlannerStatus::statusCode as boolean
- Let InitPlan return PlannerStatus for better diagnosis  

Version 0.147.0
===============

- Update API to enable to reserve way points memories in `TrajectoryBase::Init` and implement it in `GenericTrajectory`.

Version 0.146.0
===============

- Officially support `chuckingDirection` in `gripperInfo` to deprecate gripper settings in `ManipulatorInfo`. Now it's recommended to use GripperInfo for `chuckingDirection` and `gripperJointNames`.
- `Manipulator` has caches for `chuckingDirection` and `gripperJointNames` independent from those in `ManipulatorInfo`. Those in Manipulator are determined both by `GripperInfo` and `ManipulatorInfo`.
- Keep code in `ManipulatorInfo` for backward compatibility purpose.
- Deprecate the unused API for Manipulator about chucking. Remove `SetClosingDirection` and `SetChuckingDirection`, since these seem unused.

Note for backward compatibility
-------------------------------

If loading scenes saved by the old openrave on the latest openrave, it requires the code in `ManipulatorInfo`. In addition, some of the downstream code uses `AddManipulator` to define temporary manipulator, and it requires setting in `ManipulatorInfo`. Thus, this MR keeps the infomration in `ManipulatorInfo`. Instead, `Manipulator` class has its own caches. That way, if the openrave loads the cleanly-migrated scene (e.g. setting is only in `GripperInfo`) and saves it, it keeps clean (e.g. `ManipulatorInfo` does not have settings).

Version 0.145.0
===============

- Rename TimeUnit into TimeDurationUnit and create a new TimeStampUnit

Version 0.144.4
===============

- Optimize processing of ignore links for grabbed bodies.

Version 0.144.3
===============

- Maintain the grabbing state while updating environment through notifier.

Version 0.144.2
===============

- Implement `env.drawarrow` for the qtosg viewer.

Version 0.144.1
===============

- bug fix in `VectorBackedMap::Insert`.

Version 0.144.0
===============

- Reduce memory usage by `IkFailureInfo`.

Version 0.143.4
===============

- Fix environment viewers did not start because RaveDestroy() stopped the thread for viewers and RaveInitialize() did not restart it.

Version 0.143.3
===============

- Fix python management of environment viewers to be safe. All resources will remain used solely by the viewer thread.
- Fix Manipulator's `GetArmDOFValues` and `GetGripperDOFValues` so that they return an empty vector when the respective vindices is empty instead of returning the entire robot dof values.

Version 0.143.2
===============

* Speed up `poseTransformPoints` by taking advantage of contiguous numpy array when extracting values from inputs as well as caching intermediate values for transform computation.

Version 0.143.1
===============

- Instead of unconditionally resetting BodyState in _UpdatePublishedBodies, first test whether the state has already been initialized from the given body / update stamp. If it has, skip re-extracting all data. Since bodies are in a relatively stable order, this significantly improves average-case performance.
- Add centidegree unit definition.
- Cache the absence of collision bodies for a kinbody in the FCL collision manager, improving collision checking performance

Version 0.143.0
===============

- Allow env.drawlabel to specify size of characters.

Version 0.142.1
===============

* Clamp camera distance in the viewer to prevent invalid values in the published state

Version 0.142.0
===============

- Add robotControllerAxisManufacturerCode so that servo drives from different manufacturer connected to daisy chain can be handled.
- Fix unbounded growth of _vmimic
* Add ViewerBase::SetUserText to customize HUD text size

Version 0.141.2
===============

* Fix the issue that second-to-last configuration along the given path segment may not be checked in `Check` function.

Version 0.141.1
===============

* Fix the issue that some robot configurations might not be checked in `Check` function.

Version 0.141.0
===============

- Add IkFailureAccumulatorBase to allow for cache of IK failure data and statistics gathering.

Version 0.140.0
===============

- Cleanup CollisionReport to be more memory efficient and unify single collision vs all collisions.

- Add IkFilterInfo and IkFailureAccumulator to allow for fast accumulation of IK failures.

Version 0.139.2
===============

* Fix link traversal order when calculating internal shortest path information

Version 0.139.1
===============

* Add new interpolation type of "max"
* Ignore NaN in joint values to preserve the old joint value
* Support NaN in xml deserialization

Version 0.139.0
===============

* Initialization of internal costs in KinBodies now only considers links that are part of a joint
* Trimesh construction in KinBodies optimized to reduce reallocs
* FCLRave no longer re-initializes all callbacks on link state change
* Calls to `KinBody::Link::InitGeometries` no longer generate two update generations for `_PostprocessChangedParameters`, allowing for a reduction in callback overhead
* FCLRave geometry callbacks now only update when the link has actually changed
* Costly-in-aggregate `std::bind` calls to handle exceptions in FCLRave replaced with scoped cleanup classes

Version 0.138.0
===============

* Added new apis efficient sampling of trajectory range
Version 0.137.0
===============

* Add `GetId` to python bindings

Version 0.136.1
===============

* Exclude virtual links (links with no geometries) from jittering computation

Version 0.136.0
===============

* Set correct geometry group name for fclspace

Version 0.135.2
===============

* Fix the issue that grabbed bodies are not checked for collision when their grabbing links are not collision-enabled.

Version 0.135.1
===============

* Fixed a dictionary inside gripperInfo be wiped out after modification. 
* Optimize collision checking by FCL for GeometryType.Container and GeometryType.Cage.

Version 0.135.0
===============

* Add an OBB intersection check function

Version 0.134.2
===============

* Fixed ExtractAll not returning removed bodies correctly

Version 0.134.1
===============

* Fixed QtCoinViewer SetUserText, fixing compilation

Version 0.134.0
===============

* Add AABBFromOrientedBox

* Add ViewerBase::SetUserText

Version 0.133.3
===============

* Fix changing bias for the configuration jitterer and support more dofs than the arm joints.
* Fix `KinBody::RegrabAll` to not accidentally invalidate `Grabbed::_setGrabberLinkIndicesToIgnore`.

Version 0.133.2
===============

* Fix not initializing grabbed bodies to self-collision checker when cloning KinBody, restoring grabbed state from the state saver.
* Fix cloning _listNonCollidingLinksWhenGrabbed to different env

Version 0.133.1
===============

* Fix cache of FCLCollisionManagerInstance for self-collision checker wasn't cleared for previously grabbed bodies even when they were removed from the env.

* Fix initializing _listNonCollidingLinksWhenGrabbed based on incorrect grabbed bodies when grabbed bodies are shuffled between creation of Grabbed and Grabbed::ComputeListNonCollidingLinks.

Version 0.133.0
===============

* Fix nonAdjacentLinks and _listNonCollidingLinksWhenGrabbed were affected by collision callbacks.

Version 0.132.0
===============

* Fix bugs around multiple grabbed bodies
  1. Self-collision between grabbed bodies were checked even after the grabbed body was released under the certain condition.
  2. When cloning a kinbody with multiple grabbed bodies, `Grabbed::_listNonCollidingLinksWhenGrabbed` was not copied properly. caused `std::vector` range error.
* When loading connected body, also have to prefix "grippername" and "grippernames"

Version 0.131.2
===============

* Python binding of CheckCollisionRays takes checkPreemptFn to allow for early canceling.

Version 0.131.1
===============

* Optimization on Jitterers

Version 0.131.0
===============

* Add GPG capability to decrypt scenes when loading.

Version 0.130.3
===============

* Initialize __mapReadableInterfaces on InitFromXXX functions such as InitFromKinBodyInfo

Version 0.130.2
===============

* Initialize __mapReadableInterfaces on InitFromKinBodyInfo

Version 0.130.1
===============

* Export some of major openravepy symbols so that user can call python from c++ with openrave major classes

Version 0.130.0
===============

* Add KinBody::GetMass

Version 0.129.1
===============

* Support 2**64-1 python integer to rapidjson.

Version 0.129.0
===============

* Support readable interfaces for joints.

Version 0.128.0
===============

* Extract the readable interface management into `ReadablesContainer`, and have both KinBody and Link derive from it.

Version 0.126.0
===============

* Add :meth:`ExtractInfoOptions` to `KinBody.ExtractInfo` to allow getting an info without having the body be added to the environment.

Version 0.125.0
===============

* Revert cylinder changes.
* Add ConicalFrustum geometry.

Version 0.124.1
===============

* Fix condition in GetCylinderRadius warning message.

Version 0.124.0
===============

* Replace unit with UnitInfo object

Version 0.123.1
===============

* Add backward compatibility to deserialize OpenRAVE::geometry::RaveOrientedBox<T>

* Add "axial" geometry type.
    
Version 0.123.0
===============

* Add conical frustum geometry support (extending current cylinder).

Version 0.122.1
===============

* Fix LoadJsonValue(rValue, std::vector<Transform>) not compiling

Version 0.122.0
===============

* Add Reset function in IkParameterization

Version 0.121.2
===============

* Remove leftover RemoveKinBody calls from EnvironmentBase::Read[xxx] functions

Version 0.121.1
===============

* Improved message in openravejson.h

Version 0.121.0
===============

* Add a modifiedAt field for KinBody and EnvironmentInfo that tracks the modifiedAt on the filename.

Version 0.120.0
===============

* Add optional uri argument for LoadJSON
* Add ReadRobotJSON and ReadKinBodyJSON

Version 0.119.8
===============

* Remove RemoveKinBody calls from EnvironmentBase::Read[xxx] functions

Version 0.119.7
===============

* Support loading kinbody data with a references chain of 3 layers or more.

Version 0.119.6
===============

* Add excludeBodyId option to JSON reader

Version 0.119.5
===============

* Instead of sampling and rejecting times, directly sample times in `ParabolicSmoother2`.

Version 0.119.4
===============

* support std::vector<OpenRAVE::RaveVector<T>> serialization

Version 0.119.3
===============

* Expose ConvertUnitScale to python

Version 0.119.1
===============

* Fix not considering rotor inertia in inverse dynamics when velocity is 0

Version 0.119.0
===============

* Add OpenRAVE units enums and helper functions

Version 0.118.0
===============

* kinematics geometry dynamics hash cache is not properly invalidated when connected body active state cahnges

Version 0.117.0
===============

* Add a command to toggle crop container margins visibility

* Render crop container margins as colored boxes, add corresponding labels

* Fix transparency rendering logic in OSG

Version 0.116.0
===============

* Add GeomeryInfo::GetSideWallExists

Version 0.115.1
===============

Python
------

* Add conversion python bindings override

Version 0.115.0
===============

* Allow KinBody::Geometry.InitFromGeometries to be called with a vector of GeometryInfo objects.

Version 0.114.1
===============

Core
----

* Allow updating of environment objects via JSON Reader (via `.Environment.DeserializeJSONWithMapping`) where only **name** specified, but not **id**.

Version 0.9.0
=============

Git Commit: **Unreleased**

Initial Release: **Unreleased**

Core
----

* Added :class:`KinBody.LinkInfo` and :class:`KinBody.JointInfo` classes in order to programatically build robots by calling :meth:`.KinBody.Init`.

* Fixed bugs in RobotBase::CalculateActiveJacobian (thanks to John Schulman)

* SetUserData now supports a key to allow different modules to store their own uninterrupted user data. KinBody.SetCollisionData, KinBody.SetPhysicsData, KinBody.SetViewerData are deprecated. It can also be called through const pointers.

* Added :meth:`.KinBody.Link.ComputeLocalAABB` to get local AABB of the link.

* Added :meth:`.RaveGetAffineDOFValuesFromVelocity` and :meth:`.RaveGetVelocityFromAffineDOFVelocity` for velocity conversion of affine values.

* Added :meth:`.ConfigurationSpecification.GetSetFn` and :meth:`.ConfigurationSpecification.GetGetFn` for general setting/getting functions of a configuration.

* :meth:`.KinBody.SetDOFVelocities` now accepts indices

* Fixed stale group names in KinBody _spec, Robot _activespec, and IdealController groups; :meth:`.ConfigurationSpecification.FindCompatibleGroup` now more strict.

* Many methods in :class:`.InterfaceBase` have not become multi-thread safe.

* Added :meth:`.SpaceSample.SampleSequenceOneReal` and :meth:`.SpaceSample.SampleSequenceOneUINT32` for easier retrieval of samples.

* Added getting and settings custom float, int, and string parameters to links and joints. Examples are :meth:`.KinBody.Link.GetFloatParameters`, :meth:`.KinBody.Link.SetFloatParameters`, :meth:`.KinBody.Joint.GetFloatParameters`, :meth:`.KinBody.Joint.SetFloatParameters`.

* Added :meth:`.KinBody.Link.GetInfo`, :meth:`.KinBody.Joint.GetInfo`, and :meth:`.KinBody.Geometry.GetInfo` for getting all properties.

* Added :meth:`.Robot.Manipulator.CheckEndEffectorSelfCollision` and :meth:`.Robot.CheckLinkSelfCollision` for self-collision checking.

* Added **collisionchecker** parameter to :meth:`.KinBody.CheckSelfCollision` to allow collision checkers not added to the environment to run the self-collision process with grabbed bodies.

* :meth:`.Robot.CheckSelfCollision` now supports :ref:`CollisionOptions.Distance` option to get accurate self distance.

* Renamed :meth:`CollisionChecker.CheckSelfCollision` to :meth:`CollisionChecker.CheckStandaloneSelfCollision` to make it clear grabbed bodies are not checked.

* **Links can now store different geoemtry groups for different purposes.**

  * Added _mapExtraGeometries to :class:`.KinBody.LinkInfo`. Added :meth:`.KinBody.Link.InitGeometriesFromGroup`, :meth:`.KinBody.Link.SetGroupGeometries`, :meth:`.KinBody.Link.GetGroupNumGeometries`, and :meth:`.KinBody.SetLinkGeometriesFromGroup`

* Possible to bulk enable/disable links via :meth:`.KinBody.SetLinkEnableStates` and :meth:`.KinBody.GetLinkEnableStates`.

* Add faster methods for checking revolute/prismatic joints per dof :meth:`.KinBody.IsDOFRevolute` and :meth:`.KinBody.IsDOFPrismatic`

* Added python bindings to MultiControllerBase interface and took steps toward making it an official interface (thanks to Michael Koval).

* Added :class:`ElectricMotorActuatorInfo` and the corresponding python bindings and XML readers.

Collision Checking
-----------------

* Collision Checkers now support prioritizing certain geometry groups via :meth:`.CollisionChecker.SetGeometryGroup`

* KinBody can have own collision checkers settable via :meth:`.KinBody.SetSelfCollisionChecker`. Reason is to allow different geometry to be used for self and enviornment collisions. 

C Bindings
----------

* Added pure C bindings in the **include\/openrave_c** folder with **libopenrave_c** and **libopenrave-core_c** libraries.

C# Bindings
-----------

* Added C# bindings based on the C bindings (thanks to Jodie Wetherall)

Inverse Kinematics
------------------

* **ikfast** can detect aligned axes and give infinite solutions.

* Fixed many bugs in **ikfast** for 6 DOF non-trivial kinematics.

* Added many more degenerate case checking to **ikfast**.

* Fixed bug in ikfastsolver.cpp that prioritizes solutions based on configuration distance.

* :mod:`.database.inversekinematics` does a better job of automatically choosing a free joint for redundant kinematics.

* Fixed major bug in :ref:`IkFilterOptions.IgnoreEndEffectorCollisions` implementation.

* Added :ref:`IkFilterOptions.IgnoreEndEffectorSelfCollisions` for ignoring self-collision with end effector.

* Added  :meth:`.IkSolverBase.CallFilters` to call only the ik solver filters when the iksolution is already known.

Planning
--------

* Added a new PlannerParameters parameter called **_checkpathvelocityconstraintsfn** that also takes in the velocity of the current configuration space. It takes a set of options via :class:`.ConstraintFilterOptions` to allow separation of different constraints depending on the planner context, and it returns a :class:`.ConstraintFilterReturn` with info on what failed. Deprecated the old **_checkpathconstraints**. 

* Added :class:`.planningparameters.ConstraintTrajectoryTimingParameters` that allows more fine grained control of constraints for parabolic smoothing.

* Path retiming now treats PlannerParameters::_fStepLength as the robot controller control time

* Added options parameter to :meth:`.Planner.PlannerParameters.serialize`

* Speed up of smoothing algorithms by early rejecting bad candidates.

* Added much faster linear smoother :ref:`linear smoothing <planner-linearsmoother>` which can also do per-DOF smoothing.

* planningutils smoothing and retiming functions like :meth:`planningutils.SmoothActiveDOFTrajectory` now return planning failure rather than to throw exceptions.

* Removed fallback on linear smoother in :meth:`.PlannerBase._ProcessPostPlanners`

* Added several helper classes that cache parameters values so they are faster to bulk execute: :class:`.planningutils.AffineTrajectoryRetimer`, :class:`.planningutils.ActiveDOFTrajectoryRetimer`, :class:`.planningutils.ActiveDOFTrajectorySmoother`

* Added new :class:`.planningutils.DynamicsCollisionConstraint` for maintaining both collision and dynamics constraints.

* Added new jitter function using only PlannerParameters configuration called :meth:`.planningutils.JitterCurrentConfiguration`

* Add :meth:`.planningutils.InsertWaypointWithRetiming` and :meth:`.planningutils.InsertWaypointWithSmoothing` to insert a waypoint in a trajectory with a custom planner and configuration.

* Many fixes for **multidofinterp=2** setting in the parabolic path smoother.

* Added _nRandomGeneratorSeed to :class:`.Planner.PlannerParameters` in order to control all random seeds in the process.

* Constraint parabolic smoother (:ref:`planner-constraintparabolicsmoother`) that reduces number of parabolic arcs, maintains controller timestep constraints, and bounds acceleration (thanks to Cuong Pham)

Physics Engine
--------------

* Fixes in Bullet Physics Engine to make it behave more realistic.

* XML interface for bullet to tune the parameters.

Python
------

* Added __hash__ to most classes like KinBody.Link, Robot.Manipulator, etc so they can be used in dictionaries.

* Register :meth:`RaveDestroy` function call on sys exit (John Schulman).

Misc
----

* Fixed :meth:`.planningutils.JitterTransform` and added openravepy wrapper

* Fixed opening DirectX files as environment files

* Fixed destruction order bug in qt/coin viewer.

* Add ``OPT_IKFAST_FLOAT32`` cmake option to control whether 32bit float ikfast shared objects can be loaded.

* Switched collada writing to write all geometries regardless if they are similar (default was to reuse data)

* qtcoin video size recording can be changed with the Resize command. (Robert Ellenberg)

* Simulation thread timing tweaked and more accurate to real time. (Robert Ellenberg)

* collada-dom DAE is now globally managed so that it doesn't release its resources everytime a collada object is loaded. This also solves many random crashes.

* Can open binary DirectX files

* Added many helpers in `openrave/xmlreaders.h <../coreapihtml/xmlreaders_8h.html>`_ to parse and write XML.

* Writing COLLADA now writes the joint values directly in the top-level instance_articulated_system

* Added :meth:`.TrajectoryBase.Swap` for fast swapping of trajectory data

* Fixed bug in IkFilterOptions.IgnoreCustomFilters ik solver option.

Version 0.8.2
=============

Git Commit: edc7721cb84cb97d96bfd2d5afda1b0f7b9026ff

Initial Release: 2012/10/18

Core
----

* fixed deadlock condition with KinBody change callbacks

COLLADA
-------

* fixed bug in collada reader when binding models and axes when reading external files

* allow reading and writing of collision information for each link via **<link_collision_state>**

* allow writing of extra data like manipualtors, enabled links for external files.

* fixed transparency writing/reading. In COLLADA transparency=1 is opaque.

* fixed writing bug in lower/upper limits

Inverse Kinematics
------------------

* Fixed major bug in inverse kinematics rounding.

* Fixed degenerate case in ikfast.

Misc
----

* fixed ipython drop-in console with "openrave.py -i" for recent ipython versions (tested up to 0.13)

* can retrieve colors from VRML/IV

* added support for **grabbody** configuration group to IdealController

Version 0.8.0
=============

Subversion Revision: r3622

Initial Release: 2012/09/02

Core
----

* Fixed regrabbing when enabling/disabling grabbed bodies

* Added KinBody::Prop_LinkEnable that allows other objects to track enable changes for a body.

* Allow dynamic setting of link inertial parameters

* Fixed converting from dof velocities to link velocities (:meth:`.KinBody.SetDOFVelocities`)

* Fixed mimic joint computation of velocities/accelerations

* Fixed jacobian computation for mimic joints

* Added :meth:`.KinBody.GetLinkAccelerations` to compute link accelerations from dof accelerations.

* Added invese dynamics computation (torques from robot state) via :meth:`.KinBody.ComputeInverseDynamics`. Can also return component-wise torques with **KinBody.ComputeInverseDynamics(accel,None,returncomponents=True)**  (thanks to Quang-Cuong Pham)

* Added second derivative hessian computation of joints :meth:`.KinBody.ComputeHessianTranslation`, :meth:`.KinBody.ComputeHessianAxisAngle`

* Fixed bug in geometry collision meshes :meth:`.KinBody.Link.GeomProperties.GetCollisionMesh`.

* Added `openrave/plannerparameters.h <../coreapihtml/plannerparameters_8h.html>`_ to official OpenRAVE headers

* Added new :ref:`.KinBody.Joint.Type.Trajectory` joint type allowing a joint to transform a child link in any way.

* Added :meth:`.RaveSetDataAccess` to restrict filenames from only being opened from $OPENRAVE_DATA directories

* Created a new class to store geometry info :class:`.KinBody.Link.GeometryInfo` that can be used to initialize new geometry objects via :meth:`.KinBody.InitFromGeometries`. **could break existing code**.

* created new `openrave/xmlreaders.h <../coreapihtml/xmlreaders_8h.html>`_ to hold XML readers classes like  :class:`.xmlreaders.TrajectoryReader` for parsing trajectory files, and :class:`.xmlreaders.GeometryInfoReader` for parsing geometries.

* custom interface xml readers with top-level interface type xmlid get stored into :meth:`.Interface.GetReadableInterfaces`

* Added :meth:`.Environment.Clone` for quick synchornization cloning depending on how big the differences between the original environment is.

* Update velocity of grabbed objects.

* Added :class:`.Robot.ManipulatorInfo` to hold initialization info for manipulators. Can now dynamically add/remove manipulators with :meth:`.Robot.AddManipulatotr` and :meth:`.Robot.RemoveManipulator`.

* KinBody StateSaver classes can transfer restoring state to different kinbody/robot.

* fixed major bug in :meth:`.ConfigurationSpecification.InsertJointValues`

* added :meth:`.ConfigurationSpecification.AddDerivativeGroups`, :meth:`.planningutils.ComputeTrajectoryDerivatives`

* **checklimits** parameter in :meth:`.KinBody.SetDOFValues` is now an enum :meth:`.KinBody.CheckLimitsAction` that controls warning actions

* Added :meth:`.Interface.Serialize` method for exporting interface information to XML (COLLADA/OpenRAVEXML), and created new :class:`.BaseXMLWriter` class to handle managing this serialization.

* Added :meth:`.Interface.SetReadableInterface` and :class:`.XMLReadable` to allow readable objects to be editing in python.

* Fixed bug with plugin loading when shared object is not an OpenRAVE plugin.

* Added OpenRAVE_PYTHON_DIR export to openrave-config.cmake

* Added :meth:`.RaveFindLocalFile` to find local resource files in the OpenRAVE path.

* Added **timeout** fields to a lot of Environment.Get\* methods to avoid deadlocks.

Inverse Kinematics
------------------

* ikfast switch to sympy 0.7.x (old sympy 0.6.x files are still present, but will not be updated anymore)

* Can add custom data to IkParameterization that is also passed to the ik filters. :meth:`.IkParameterization.SetCustomData`

* Can use IkParameterization to :meth:`.Robot.Manipulator.CheckEndEffectorCollision` even if it isn't a Transform6D type.

* Added velocities enumerations to IkParameterizationType (like IkParameterizationType.Transform6DVelocity), coordinate transforms can handle velocities.

* Added **IkParameterization * transform** right-transformation

* Added IK solver error codes for notifying user where IK failed.

* :meth:`.IkSolver.Solve` and :meth:`.Robot.Manipulator.FindIKSolution` now returns results through the :class:`.IkReturn` object. It can output reason of IK failures (:class:`.IkReturnAction`) and custom data returned from IK filters.

* Many ikfast bug fixes, upgraded version to **60**

* ikfast now comes with an `ikfast.h  <../coreapihtml/ikfast_8h.html>`_ header file that can be used to load all the ik solvers. Check out share/openrave-X.Y/ikfast.h. **breaks existing code directly linking ikfast c++ files**.

* Much more robost implementation of :ref:`module-ikfast-loadikfastsolver` that computes its own ikfast files rather than relying on python inversekinematics db calls.

* Added :ref:`.KinBody.SetNonCollidingConfiguration`

Planning
--------

* Added :meth:`.Planner.PlannerParameters.SetConfigurationSpecification` to set planner parameters space directly from configuration specification.

* Added :class:`.Planner.PlannerParameters.StateSaver` for saving states

* Added :meth:`.planningutils.SmoothTrajectory`, :meth:`.planningutils.RetimeTrajectory` that work directly on the trajectory configuration space.

* Added :meth:`.planningutils.InsertWaypointWithSmoothing` for quickly inserting waypoints into trajectories while doing some smoothing.

Database
--------

* Introduced HDF5 loading/saving of the :mod:`.databases.kinematicreachability` and :mod:`.databases.linkstatistics` making computation much faster, it also allows C++ to access it.

Viewer
------

* Check if **DISPLAY** environment variable is set for linux systems before creating the viewer (thanks to Chen Haseru).

* Fixed dead lock condition when destroying items, by introducing Item::PrepForDeletion

* Added Qt/OpenSceneGraph viewer from Gustavo Puche and the OpenGrasp project.

* Converted many qtcoinrave shared pointers to weak pointers to prevent circular dependencies, fixed race conditions with invalid weak_ptr.

COLLADA
-------

* COLLADA writer/reader supports joint **circular**, **weight**, and **resolution** properties

* COLLADA support for **<instance_node>** and saving/restoring scenes with similar bodies.

* COLLADA can read/write geometric primitives like boxes, cylinders, etc through new :ref:`collada_geometry_info` tag

* COLLADA can read/write XMLReadable interfaces registered through :meth:`.RaveRegisterXMLReader`

* COLLADA can read/write the grabbed state of robots through :ref:`collada_dynamic_rigid_constraints`

* COLLADA can read external files references through the **openrave://** URI scheme

* COLLADA can write files with external references by passing in **externalref=\*** option.

* COLLADA writer has options to skip writing geometry, physics, and custom data.

Misc
----

* Mac OSX compatibility: openrave.py now runs the viewer in the main thread for Mac OSX.

* Added :meth:`.misc.OpenRAVEGlobalArguments.parseAndCreateThreadedUser` and :meth:`.misc.SetViewerUserThread` to allow viewer to be run in main thread while user functions are run in a different thread. All examples use this now.

* Added :mod:`.examples.pr2turnlever` python example and **orpr2turnlever** C++ example.

* Clang compiler support

* Support doc internationalization using sphinx 1.1

* Added **orplanning_multirobot** C++ example to show how to plan with multiple robots in same configuration space

* Added new conveyor robot :ref:`robot-conveyor` that creates trajectory joints.

Version 0.6.6
=============

Subversion Revision: r3401

Initial Release: 2012/06/29

Misc
----

* Assimp 3 compatibility

* Collada 2.4 compatibility

* fparser 4.5 compatibility

* sympy 0.7.x compatibility (ikfast)

Version 0.6.4
=============

Subversion Revision: r3191

Initial Release: 2012/04/13

Core
----

* Added more :ref:`.ErrorCode` error codes and many new types of OPENRAVE_ASSERT_X macros.

* Added `openrave/utils.h  <../coreapihtml/utils_8h.html>`_ file for common programming constructs not related to the OpenRAVE API.

* Fixed bug in closed-chain kinematics when static links are present.

* Added :meth:`.RaveClone`

* Added :class:`.SerializableData` that derives from :class:`.UserData` allowing C++ user data to be saved and transferred.

* Set better epsilon limits throughout the code

* dofbranches are now used to set/get joint values greater than 2*pi range. Added support in openravepy KinBody.XLinkTransformations 

* The rigidly attached links of grabbed links of a robot are now always ignored, collision is never checked between them.

* Fixed trajectory sampling/interpolation for IkParameterization

* Removed operator T*() from geometry::RaveVector, **could break existing code**.

Inverse Kinematics
------------------

* All IK solutions returned for revolute joints with ranges greater than 2*pi radians by adding +- 2*pi until limits reached.

* Fixed ManipulatorIKGoalSampler for returning original ik indices.

* Fixed ikfast bug in solve5DIntersectingAxes

Planning
--------

* Fixed bug in retiming/smoothing planners taking in inconsistent trajectory configurations.

* Fixed :meth:`.planningutils.ReverseTrajectory` for linearly interpolated trajectories.

* Fixed grasp offsets and trajectory combining in :ref:`module-taskmanipulation-graspplanning` and :meth:`.planningutils.InsertActiveDOFWaypointWithRetiming`.

* The rplanners RRTs now respect the PA_Interrupt actions from the PlanCallbacks. The callbacks are also transferred to the post-process planners.

* Added parabolic retiming of IkParameterization

* Added planner parameters option to force max acceleration

Grasping
--------

* Fixed several grasperplanner bugs: one in returning no solution when last point is in collision.

Python
------

* Setup openravepy logging hierarchy, colorized logging output with logutils library.

* Added GetCode to python openrave_exception class

* Added :meth:`.misc.InitOpenRAVELogging` to setup global python logging handlers.

Physics
-------

* fixed many bugs with bullet physics, static links are supported

Examples
--------

* Added **orplanning_door** C++ example to show how to plan with robot+door at same time.

* Added :mod:`.examples.inversekinematicspick` python example to show IK picking.

* Introduced a simple framework for the C++ examples in cppexamples/orexample.h (class OpenRAVEExample). Most C++ examples now use it.

Misc
----

* Removed isosurface computation from linkstatistics since it was buggy. Now forcing linkstatistics generation of all planning models. Also fixed bug with cross-section computation.

* Installing **openrave.bash** to share folder to allow users to easy set paths for openrave runtimes.

* Fixed :meth:`.planningutils.RetimeActiveDOFTrajectory` and :meth:`.planningutils.RetimeAffineTrajectory` when trajectories have timestamps.

* Starting with FParser 4.4.3, can use the library without local modifications. Also check for installations with cmake's find_package.

* Fixed several race condition with video recording (VideoRecorder interface), viewer exiting, and other threads.

* Mac OSX compatibility: openrave executable now creates the viewer in the main thread.

* Fixed render scale when non-xml file is loaded as a kinbody.

* Returned ik solutions from :meth:`.Robot.Manipulator.FindIKSolutions` are prioritized by minimum distance from joint limits.

* Fixed environment cloning of iksolvers set by LoadIKFastSolver.

* Added multi-threading C++ example **ormultithreadedplanning**.

* Fixed bug in IkParameterization::ComputeDistanceSqr

* Added conversion to DH parameters with :meth:`.planningutils.GetDHParameters`

Version 0.6.2
=============

Subversion Revision: r3061

Initial Release: 2012/02/04

Planning
--------

* CloseFingers/ReleaseFingers now only check collisions between fingers, so robot can be in collision when performing this

* :ref:`module-basemanipulation-movehandstraight` replaced :meth:`.planningutils.SmoothAffineTrajectory` call with :meth:`.planningutils.RetimeAffineTrajectory`

* Fixed :ref:`planner-workspacetrajectorytracker` filter issues related to MoveHandStraight

* Fixed :ref:`planner-lineartrajectoryretimer` interpolation issue

* Better error handling for smoothing/retiming failures.

* Task GraspPlanning now respects approach offset distance

* Parabolic Smoother updates (thanks to Kris Hauser)

* rplanners RRTs now track initial configuration indices

Sampling
--------

* Robot Configuration Sampler now respects circular DOFs (including affine rotation).

Inverse Kinematics
------------------

* ikfast computation of katana ik goes from 77% to 93% success rate.

Trajectory
----------

* :meth:`.Trajectory.Insert` overwrite option now does not touch unspecified data

Misc
----

* If trajectory timing is not initialized, use retimer rather than smoother

* Using ode in multi-threaded environments now works when cmake flag ODE_USE_MULTITHREAD is not specified. Ubuntu installations shouldn't crash anymore.

Version 0.6.0
=============

Subversion Revision: r3033

Initial Release: 2012/02/01

Core
----

* Correctly cloning physics/collision/viewers.

* By default all SetDOFValues/SetActiveDOFValues methods check joint limits

* Joint limits on circular joint now returned as -BIGNUMBER,BIGNUMBER.

* Added :meth:`.KinBody.Joint.SubtractValues`

* **interpolation** is set to empty in configurations returned by :meth:`.KinBody.GetConfigurationSpecification` and :meth:`.Robot.GetActiveConfigurationSpecification`.

Planning
--------

* Fixed segment feasibility checking on parabolic smoother by using perterbations, now most small collisions are avoided.

* **Many** fixes for :mod:`.examples.constraintplanning` demo and GripperJacobianConstrains class used for linear constraint planning.

* Fixed :ref:`.planningutils.JitterActiveDOF` when constraints are used.

* Fixed linear smoothing fallback when parabolic smoother fails.

* Added many more constraints checking to :ref:`.planningutils.VerifyTrajectory`

* Added very simple parabolic retimer :ref:`planner-parabolicretimer`

* If robot originally colliding, MoveToHandPosition/MoveManipulator correctly add the colliding configuration to the trajectory.

Python
------

* All name strings are now returned/set as unicode objects. All openravepy objects support __unicode__

Inverse Kinematics
------------------

* Fixed crash when smoothing close configurations.

* Fixed C++ IK generation command :ref:`module-ikfast-addiklibrary`

* ikfast compute Universal Robots UR6-85-5-A arm IK

Misc
----

* Fixed ``openrave.py --database inversekinematics --show``

* Fixed ``--graspingnoise`` when multi-threading is used

* Fixed default value for :ref:`.Robot.GetActiveConfigurationSpecification`

* Fixed GenericTrajectory sampling with circular joints

Version 0.5.0
=============

Subversion Revision: r2988

Initial Release: 2012/01/20

Core
----

* fixed physics simulation loop freezing, added tests

* fixed "prefix" attribute when colldata models are used.

* added "scalegeometry" attribute to kinbody loading. can have different scales along XYZ.

* Geometry files imported with assimp now load multiple geometries per material in order to preserve colors. Added :meth:`.KinBody.InitFromGeometries`.

* KinBody::KinBodyStateSaver and RobotBase::RobotStateSaver now have **Restore** functions that allows users to get back to the original robot without having to destroy the handle.

* Now properly handling inter-grabbed-body collisions: if two grabbed bodies are initially colliding when grabbed, then their self-colision should be ignored. Also fixed a bug with :meth:`.Robot.Manipulator.CheckEndEffectorCollision`

* **Major**: Added a new class :class:`.ConfigurationSpecification` to manage configuration spaces, it is shared by both planners and trajectories. The specification can hold joint values, transformation values, etc.

* Separated the affine DOF spece configuration from robot class into the global openrave space. See :class:`.DOFAffine`, :meth:`.RaveGetIndexFromAffineDOF`, :meth:`.RaveGetAffineDOFFromIndex`, :meth:`.RaveGetAffineDOF`, and :meth:`.RaveGetAffineDOFValuesFromTransform`

* Can now reset the local manipulator coordinate system with :meth:`.Robot.Manipulator.SetLocalToolTransform`

* Added parsing of kinematics for DirextX files (\*.x).

* COLLADA: reading/writing now preserve the body DOF indices order by storing actuator information, now supports manipulator <direction> tag.

* Fixed computation of mass frames in XML/COLLADA parsing. :class:`.KinBody.Link` now holds a mass frame with inertia along the principal axes.

Inverse Kinematics
------------------

* added :meth:`.IkSolver.RegisterCustomFilter` that allows any number of filters to be registered with priority. :meth:`.IkSolver.SetCustomFilter` is deprecated.

* Fixed TranslationDirection5D IK bug, upgrade ikfast version

* ikfast IkSolvers only check collisions of links that can possible move due to new joint values.

* Added new :class:`.IkFilterOptions.IgnoreEndEffectorCollision` option, this disables the end effector links and their attached bodies from environment collision considerations.

* fixed ikfast bugs: prismatic joints, precision issues. ikfast version is now **52**.

* Added new IK types: :meth:`.TranslationXAxisAngle4D`, :meth:`.TranslationYAxisAngle4D`, :meth:`.TranslationZAxisAngle4D`, :meth:`.TranslationXAxisAngleZNorm4D`, :meth:`.TranslationYAxisAngleXNorm4D`, :meth:`.TranslationZAxisAngleYNorm4D`

Grasping
--------

* fixes in grasping with standoff

* added IK checking option to :ref:`module-grasper-graspthreaded`, showing usage in :mod:`.examples.fastgraspingthreaded` example.

* added new :mod:`.examples.fastgraspingthreaded` example to show how to use multithreaded functions to compute good grasps in real-time.

* added ``--numthreads`` option to ``openrave.py --database grasping`` to allow users to set number of threads.

* now storing translationstepmult and finestep parameters in the database since they affect success rates

Planning
--------

* Can register callback functions during planners to stop the planner via :meth:`.Planner.RegisterPlanCallback`. Planner developers should use :meth:`.Planner._CallCallbacks` to call the callbacks.

* :meth:`.Planner.PlanPath` now returns a :class:`.PlannerStatus` enum showing how planner exited. It does not support pOutStream anymore.

* Added velocity and acceleration limits to :class:`.Planner.PlannerParameters`

* Each planner needs to initialize the trajectory with :meth:`.Trajectory.Init` (GetParameters()->_configurationspecification);

* Added **minimumgoalpaths** to RRT planner to continue searching for different goals after initial path is found.

* **Major**: Added :ref:`parabolic smoothing <planner-parabolicsmoother>` as defualt smoother. The parabolic smoothing library is from `Kris Hauser's group at Indiana University <http://www.iu.edu/~motion/software.html>`_.

* added jittering of goals and openravepy bindings to :class:`.planningutils.ManipulatorIKGoalSampler`

* fixed :meth:`.planningutils.JitterActiveDOF` accidentally returning perturbed values

Trajectories
------------

* **Major**: Completely redesigned the :class:`.Trajectory` class, see :ref:`arch_trajectory` for usage.

* Added :meth:`.Trajectory.Clone`

* Changed trajectory serialization format to XML, see :ref:`arch_trajectory_format`

* Added trajectory API to openravepy.

* Trajectory retiming/smoothing performed now in planners.

* Added many useful trajectory routines in the :class:`.planningutils` namespace. For example: :meth:`.planningutils.VerifyTrajectory`, :meth:`.planningutils.SmoothActiveDOFTrajectory`, :meth:`.planningutils.SmoothAffineTrajectory`, :meth:`.planningutils.ConvertTrajectorySpecification`, :meth:`.planningutils.ReverseTrajectory`, :meth:`.planningutils.MergeTrajectories`, :meth:`.planningutils.SmoothActiveDOFTrajectory`, :meth:`.planningutils.SmoothAffineTrajectory`, :meth:`.planningutils.RetimeActiveDOFTrajectory`, :meth:`.planningutils.RetimeAffineTrajectory`

Python
------

* Added **releasegil** parameter to :meth:`.Interface.SendCommand` that can temporarily release the Python GIL.

* added two python examples showing how to use PyQt + OpenRAVE together. :mod:`.examples.qtexampleselector` :mod:`.examples.qtserverprocess`

* split openravepy into smaller files for faster compilation

* Support passing in unicode strings

Misc
----

* "skipgeometry" now being acknowledged in :meth:`.Environment.Load`, fixes the ``openrave.py inversekinematics database --getfilename`` option.

* <render> tag for non-trimesh objects works now

* more reasonable default acceleration and velocity limits

* fixed octave graspplanning demo

* odephysics now uses dJointFeedback to compute forces/torques on links

* removed **KinBody.SetGuiData** and **KinBody.GetGuiData** and replaced with :meth:`.KinBody.GetViewerData` similar to how collision/physics are handled.

* added  :mod:`.examples.cubeassembly` to show a robot assembling a cube from randomly scattered blocks.

* updated :ref:`collisionchecker-bullet` collision checker to be up to par with ODE. Now the two engines should be interchangeable,

* fixed qtcoin interface memory leak with QAction menus.

* fixed qtcoin :meth:`.Viewer.GetCameraTransform` function. now compatible with :meth:`.Viewer.GetCameraImage`

* everything compiles with Ubuntu 8.04/Python 2.5.

Version 0.4.2
=============

Subversion Revision: 2678

Initial Release: 2011/08/11

Core
----

* CMake OpenRAVE_CORE_LIBRARIES variable now returns both openrave and openrave-core.

* Now reading physics data from COLLADA files, also fixed bugs in collada readers/writers.

* Can compile without qt4 being present.

* Fixed collision caching bug with ODE/Bullet CheckSelfCollision.

Planning
--------

* MoveToHandPosition, MoveManipulator, MoveActiveJoints, and Manipulator::CheckIndependentCollision now only check the **active** links if the CO_ActiveDOFs option is set on the collision checker.

* added multiple goals to MoveManipulator and MoveActiveJoints commands

Release
-------

* Debian packages of different openrave versions will now install without conflicting with each other since they will share no common files. symlinks pointing to non-versioned programs are written in a version-independent 'openrave' package.

Python
------

* Redesigned the openravepy structure so that loading is faster and multiple openravepy versions can be selected at load time.

* Started a new :mod:`openravepy.misc` library that is not loaded by default. The OpenRAVEGlobalArguments and MultiManipIKSolver helper classes are now part of it.

Octave/Matlab
-------------

* fixed the grasping demo

* added orRobotSensorConfigure.m to power and sensors and display their data

* Octave stripping symbols

Inverse Kinematics
------------------

* Fixed major IK fast bug when intersecting axes of robot are not at the ends.

Tests
-----

* test_programs is now runnable by windows

* test_ikfast is now also included in the regular tests to determine release. The full IK tests are run separately to gather statistics on ikfast.

Grasping
--------

* grasping database now uses the producer, consumer, gatherer model, removed updateenv and disableallbodies from the generate method

* implemented the unfinished :meth:`.databases.grasping.GraspingModel.computeSphereApproachRays`

Misc
----

* fixed bug in ODE physics when contacts overflow and added check for 0 quaternions.

* ode physics is more stable, can now modify erp and cfm parameters through xml

* fixed bug grasperplanner that exits at coarse step without going to fine step phase

* fixed bug with non-adjacent link computation

* fixed bug with not checking joint limits when resetting robot pose in KinBody::_ComputeInternalInformation

* fixed bug in BaseLaser <resolution> tag

* Logging module: added exporting geometric primitives of :ref:`savescene <module-logging-savescene>`

* fixed ode bug with ray collisions now returning closest point

Version 0.4.1
=============

Subversion Revision: 2574

Initial Release: 2011/07/08

Core
----

* Fixed self-collision problem when grasping two objects (#31).

Grasping
--------

* Fixed major bug in force closure computation.

* The direction on the gripper is now a parameter of the grasp set.

* Added 5D IK support for grasp planning. Check out the :mod:`.examples.graspplanning` example. This required handling and passing goals as :class:`.IkParameterization` structures.

Version 0.4.0
=============

Subversion Revision: 2557

Initial Release: 2011/07/02

Core
----

* fixed collada loading of formulas

* fixed caching issue with ik files in ikfastsolvers

* added a new :class:`.SpaceSampler` interface for sophisticated discrete/deterministic/randomized samplers.

* deprecated the RaveRandomX functions in favor of the new samplers

* Added a Prop_RobotActiveDOFs change callback in order to catch SetActiveDOFs messages

* renamed ProblemInstance interface into Module. Users should use the ModuleBase class.

* Environment can now support multiple viewers attached to it and can query them with their name. Plotting methods through the environment send commands to all viewers at once.

* **Compatibility Break:** EnvironmentBase AddKinBody/AddRobot/AddSensor return void instead of bool.

* added a Level_VerifyPlans debug level that globally notifies planners/modules to double check their outputs. Used for testing.

* added :meth:`.KinBody.Joint.SetWrapOffset`, :meth:`.KinBody.Link.SetStatic`, :meth:`.KinBody.Link.GeomProperties.SetRenderFilename` functions

* added :meth:`.KinBody.SetZeroConfiguration` for calibration

* caching computation of hashes for faster kinbody/robot loading

* the Environment Load methods takes an attributes list, and Save method allows for selection of what gets saved.

 * renamed EnvironmentBase::TriangulateOptions to EnvironmentBase::SelectionOptions

* renamed EnvironmentBase \*XMLFile and \*XMLData methods to \*URI and \*Data.

Planning
--------

* added a new planner parameter _neighstatefn that adds two states together.

* added a RobotConfiguration sampler for sampling robot active DOFs used for planning

* added a Halton Sequence sampler

* removed the PlannerParameters::_constraintfn and replaced it with PlannerParameters::_checkpathconstraints. Combined with _neighstatefn, the behavior of the old PlannerParameters::_constraintfn can be achieved. Allows us to remove all collision calls and dependencies on robots from planners!!

* removed the PlannerParameters::_tWorkspaceGoal parameter since it is non-generic and not used in openrave.

* added PlannerParameters::_sampleinitialfn to sample initial goals for the planner

* added a _fromgoal parameter to PlannerParameters::_neighstatefn so users can know which direction the tree is growing in.

* added a new **openrave/planningutils.h** file that contains many functions/heuristics to help users build planning algorithms.

 * LineCollisionConstraint
 * SimpleDistanceMetric
 * SimpleNeighborhoodSampler
 * ManipulatorIKGoalSampler
 * VerifyTrajectory
 * JitterActiveDOF
 * JitterTransform

* added VerifyTrajectory command in BaseManipulation.

* fixed major bug in :ref:`WorkspaceTrajectoryTracker <planner-workspacetrajectorytracker>` (ie MoveHandStraight) due to obstacle checking

* many changes to the RRT extend function to prevent infinite loops

* Jittering uses perterbutation in order to reject border collisions easily

Inverse Kinematics
------------------

* implemented '--show' command for inversekinematics

* ikfast fix in solvePairVariablesHalfAngle, lookat3d works for simple mechanisms.

* added a validation step to the ikfast openrave iksolver so wrong solutions are **never** returned.

Sensors
-------

* camera intrinsics now include distortion model and focal length, viewer rendering respects the focal length

* removed transform from laser data, all sensors have a transform data type that is not part of the data state

Viewers
-------

* viewer showing scene normals

* added a new :ref:`module-viewerrecorder` interface that can attach to viewers and record their images. The recorder works on a separate thread, so it should have a minimal impact on performance.

* Removed ffmpeg/video recording from qtcoin viewer.

* added watermarking support through :ref:`SetWatermark command <module-viewerrecorder-setwatermark>`

* deprecated the ViewerBase::RegisterCallback function and added individdual functions for item selection and new viewer image: RegisterItemSelectionCallback and RegisterViewerImageCallback

* Added ViewerBase::GetCameraIntrinsics for the current camera location

Misc
----

* added more tests: openrave global runtime, API Sanity Autotest XML

* added :meth:`.IkSolver.SetCustomFilter` in openravepy

* fixed bug in velocity controller mimic joints

* added Kawada Hiro NX (robots/kawada-hironx.zae) industrial robot model

* fixed IV/VRML model loading scaling

* removed links without any geometry attached to them from the non-adjacent lists

* added examples :mod:`.examples.simplemanipulation` (thanks to Alan Tan), added :mod:`.examples.simplegrasping`

* added GraspThreaded command to grasper plugin to allow for multithreaded computation of grasps. Added the corresponding bindings to the openravepy grasping module.

* fixed assert in ODE when collision checking with contact points.

Version 0.3.2
=============

Subversion Revision: 2452

Initial Release: 2011/05/11

Core
----

* fixed major bug in synchronizing collision and openrave world

* added openrave-robot.py which allows introspection into robot files. This deprecates openrave-hash.py. added bash completion for it.

* added openrave-createplugin.py which allows new users to easily setup the plugin directories and get something running. also works on creating executables. added bash completion for it.

* changed way of searching for collada-dom to prepare for its 2.3.1 release.

* removed a dependency on mathextra.h from geometry.h

* ReadKinBody*, ReadRobot*, and Load can now process rigid body models like IV, VRML, STL, etc and
  convert them automatically to KinBody objects. For example::

    openrave windmill.iv
    openrave test1.iv
    Environment.Load('test1.iv')
    Environment.ReadKinBodyXMLFile('test1.iv')

* fixed collada bug in parsing robot sensors, added a barrett-wam-sensors.zae file to show a working example.

Windows
-------

* small changes to the way symlinks are handled on install/uninstall since windows does not handle symlinks.

* rearranged the windows pre-compiled DLLs and added official libcollada pre-compiled DLLs.

* All openrave DLLs are now suffixed with the msvc version and openrave soversion.

Testing
-------

* fixed bugs in multiprocess plugin

* added extensive basic math and kinematics tests

* added a 'testmode' in all python examples so unit testing can run the examples safely

Release
-------

* adding the soversion suffix to all libopenrave libraries: libopenrave -> libopenraveX.Y. There is no libopenrave or libopenrave-core anymore, so linking with "-lopenrave" or "-lopenrave-core" will fail.

* releases are now suffxed with floating-point precision mode

Version 0.3.1
=============

Subversion Revision: 2402

Initial Release: 2011/04/24

Core
----

* Fixed OpenRAVE freeze when closed with Ctrl-C

* Fixed problem with detecting system crlibm installs

Python
------

* openravepy now gets copied onto the python site-packages or dist-packages folder. For Linux users, this means it is not necessary to set the PYTHONPATH anymore when installing to /usr or /usr/local.

* ikfast fixes inclusion of math libraries and python-mpmath

Release
-------

* The openravepy python bindings now get installed into the python site-packages/dist-packages folder.

* Using cpack to componentize all the installs and create debian source packages. The debian source packages are created with DebSourcePPA.cmake and can handle multiple distributions.

Version 0.3.0
=============

Subversion Revision: r2371

Initial Release: 2011/04/18

Core
----

* Moved all the header files to the 'include/openrave-$MAJOR.$MINOR/openrave' folder. 'rave' folder is now deprecated.

* Include files will now be installed in openrave-$MAJOR.$MINOR folders

* Binaries will now be suffixed with $MAJOR.$MINOR. Ie openrave0.3-config, openrave0.3.py. Symlinks will be provied to openrave

* OpenRAVE installs version-specific cmake configuration files stored in lib/cmake/openrave-$MAJOR.$MINOR/. The FindOpenRAVE.cmake file just looks for these openrave installations.

* Removed linking with Coin3d due to GPL license issue. Now will attemp to load only if a ProblemInstance supports model loading.

IKFast
------

* Added TranslationLocalGlobal6D new IK type

* Fixed inversekinematics database generator loading/caching problems. Fixed a cloning problem.

* Made sure all python examples rely on pre-generated ik files.

Release
-------

* Windows Installer using Nullsoft Scriptable Install System. It automatically downloads necessary libraries and registers openrave to the windows registry.

* Added many scripts to automate upload to sourceforge

Windows
-------

* Updated all DLLs and libraries, cleaned a lot of old stuff, now relying on official installations of boost and qt4.

* Reduced the number of MSVC special cases in the build system

Misc
----

* Fixed ivcon loading bug

* Added a ivmodelloader interface to use coin3d functionality across plugin boundaries

Version 0.2.20
==============

Subversion Revision: r2241

Initial Release: 2011/03/28

Core
----

* Addding linking with assimp. If present, libopenrave-core will not use the buggy ivcon.

* Added EnvironmentBase::ReadTrimeshFile allowing ability to load kinbody files from the openrave command line.

* Refactored openrave-core and several plugins in order to make compilation more parallelizable.

* Clone now returns a void instead of bool since it relies on exceptions for error handling instead of return values.

* Fixed many bugs with prefixing names for robots/kinbodies in the XML/COLLADA readers.

* Better detection of sympy installation. Can now use sympy system installs if they pass a "compatibility test". If 0.6.7, can patch sympy dynamically.

* removed recursive lock from plugindatabase.h

* FindIKSolution forces environment lock since it is so common to use

* Support compilation with Visual Studio 2010

Python
------

* Can now lock environments in multiple python threads without deadlocking.

IKFast
------

* ikfastsolvers: ikfast c++ files are individually compiled instead of included as headers. speeds up compilation

* perf timing is more accurate using CLOCK_MONOTONIC

* Added automatic updating of the cached files in sandbox/updateikfiles.py

* Added a lot of documentation on ikfast.

* Added 5DOF inverse kinematics: position+direction.

* Added a TranslationXY2D primitive for 2D translation (see tutorial_iktranslation2d example)

Testing
-------

* Unit testing of ikfast using python nose, developed several custom plugins in test/nosetests

* Linked with jenkins test server now at http://www.openrave.org/testing

Documentation
-------------

* Documentation infrastructure rewritten. It now uses mostly reStructuredText and compiled with sphinx. the official openrave homepage is also outputted by sphinx. this allows us to combine interfaces, testing results, python docs, and C++ docs all in one. epydoc has been removed.

* The robot database is now compiled from the ikfast results with robot images and links to the testing server.

Sensors
-------

* Removed sensor Init/Reset methods and added a Configure method for controlling power and rendering properties since all sensors will share these configurations.

* Added an actuator sensor for modeling motors, etc.

* Added a camera viewer GUI that pops up whenever the SensorBase::Configure(CC_RenderDataOn) function is called.

* Added a showsensors tutorial

Version 0.2.19
==============

Subversion Revision: r2031

Initial Release: 2011/02/17

Core
----

* Now OpenRAVE explicitly controls what symbols are exported and imported into the dynamic table. This means much faster loading times of openrave and its plugins!

http://gcc.gnu.org/wiki/Visibility

* OpenRAVE exceptions are now caught across shared object boundaries.

* Added OPENRAVE_DLL and OPENRAVE_DLL_EXPORTS to control import vs export of symbols. This changed the FindOpenRAVE.cmake file changed.

* Added a "Release" cmake build type that disables all stl/boost asserts and security checks. This will produce the most optimized code possible, but should be used only for well-tested production code. (default build is still RelWithDebInfo).

* Removed "vanchor" parameter from KinBody::Joint since it could be autogenerated.

IKFast
------

* ikfast now supports solving IK for robots that do not have intersecting axes. This includes work from Raghavan, Roth, Osvatic, Kohli, Manocha, and Canny.

* Generation process itself became about 3-5x faster. For example, the puma ik can be generated in 9 seconds and wam ik in 27 seconds. Fixes freezes users have experienced before.

* Now uses infinite precision fractions for all its computations, therefore there is no more rounding and hunting for zeros.

* PR2 IK improved a lot after replacing conic section intersection with 4th degree polynomial root finding.

* solving pairwise variables is now handles much more cases.

* 5DOF IK works and can detect special geometry like intersecting axes (katana arm)

* added sanity checks to high degree polynomials to remove solutions due to precision error

Misc
----

* Added a orpythonbinding example showing how users can register their python classes/functions with the OpenRAVE C++ framework.

Version 0.2.18
==============

Subversion Revision: r1975

Initial Release: 2011/01/18

Core
----

* moved the check_libm_accuracy script in libopenrave folder

* Moved all configuration files to the build (BINARY) folder rather than have it in source. The
  build process for configuration files changed a little to accommodate simultaneous builds with
  different options better. This allows us tohave double/float precision + debug/release all at the
  same time without forcing a rebuild. In order to avoid any collision troubles, the following files
  were renamed::
  
    classhashes.h -> interfacehashes.h
    defines.h -> config.h

* updated zlib 1.2.5 and minizip

* Added more joint types involving all permutations of revolution and prismatic joints! For example Revolute, Revolute, Revolute or Revolute,Prismatic. or Prismatic,Prismatic,Revolute. In order to support joints with multiple axes better, many of the fields were changed from single values to vectors of values. Most of the Joint::Get* methods now take an axis index.

* Organized the joint hierarchy and added a Joint::_ComputeInternalInformation to do some of the preprocessing that was previously done in the individual readers.

* Added normalizeAxisRotation - Find the rotation theta around axis such that rot(axis,theta) * q is closest to the identity rotation. This is used in extracting joint angles and converting rotation to euler angles.

COLLADA
-------

* can now read and write compressed collada files (zae)

* fixed many bugs in colladareader units

* all collada robots are offered as zae. Many previous .robot.xml robots were removed to prefer the COLLADA counterparts. The models.tgz file size reduced greatly.

* There is now a folder dedicated to all possible COLLADA robots that is seaprate from the openrave trunk:

https://openrave.svn.sourceforge.net/svnroot/openrave/data/robots

* For ROS users: There is now a collada_robots ROS package that will check out all these robots. You would need to add the following bashrc line to get them into your openrave path.

.. code-block: bash

  export OPENRAVE_DATA=$OPENRAVE_DATA:`rospack find collada_robots`/data

* can open collada visual scenes without any kinematics scene definitions (collada 1.4).

* can write physics data (masses + inertias) and collision adjacency data

Version 0.2.17
==============

Subversion Revision: r1955

Initial Release: 2011/01/09

COLLADA Robot Specification
---------------------------

Released initial specification for robotics info in COLLADA.

http://openrave.programmingvision.com/index.php/Started:COLLADA

Core
----

Mimic Joints Support Arbitrary Functions
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

It is now possible to define the value of a joint as a complex formula involving any number of joints from the robot. For example:

j2 = arctan(0.5*cos(j0)) - j1

Here's the C++ API modifications:

http://openrave.programmingvision.com/ordocs/en/html/classOpenRAVE_1_1KinBody_1_1Joint.html#a0e31c5be31c4145afa786e0c0d6a46ae

OpenRAVE XML tutorial:
http://openrave.programmingvision.com/index.php/Started:Formats#Closed-chains_and_Mimic_Joints

And of course COLLADA spec modifications necessary:
http://openrave.programmingvision.com/index.php/Started:COLLADA#formula.2Ftechnique

Complex kinematics support
~~~~~~~~~~~~~~~~~~~~~~~~~~

Kinematics hierarchy now supports closed-chains correctly. It uses graph theory to find places to find the loops and how to compute link transformations with the least dependencies. This information is pre-computed in KinBody::_ComputeInternalInformation() making calls to SetDOFValues/SetDOFVelocities much faster. Some of the added functions:

KinBody::GetClosedLoops - returns all the unique closed loops of the robot.
KinBody::GetChain - returns a chain of joints or a chain of links
KinBody::Link::GetParentLinks - returns all parent links
KinBody::Link::IsParentLink
KinBody::Joint::GetHierarchyParentLink - joint values computed in this coordinate system
KinBody::Joint::GetHierarchyChildLink - joint moves this link
KinBody::GetDependencyOrderedJoints - will return the joints in the correct topological order.

Thanks to Nick Hillier for giving us the Bobcat S185 skid-steer loader model to test closed-chains with! This robot has 11 joints with 3 closed-loops and only 2 degrees of freedom, which makes it an interesting challenge.

http://www.bobcat.com/publicadmin/viewArticle.html?id=3910

Started development on a new tool called 'fkfast'. It solves the analytic equations for closed loops. It turns out that the Bobcat fk requires a quadratic equation to be solved with coefficients involving powers up to 8. Combined with the new mimic joint features, openrave can solve and simulate the mechanism correctly! If anyone is interested in checking it out, here's the corresponding file (from ticket #94):

fkfast is still experimental, so is not as usable as ikfast. For anyone curious, the file can be found in

test/fkfast.py

Accurate/Robust Math
~~~~~~~~~~~~~~~~~~~~

Added high precision math functions using crlibm. On compilation time, OpenRAVE checks with functions from libm are inaccurate and replaces them.


Planning
--------

Introduced a new planner called "WorkspaceTrajectoryTracker" that can take arbitrary trajectories of the end effector and quickly produce smooth configuration space trajectories that can follow the workspace path. The planner can also follow constraints as specified in the PlannerParameters::_constrainfn. The "MoveHandStraight" function now defaults to this planner. There's an example that shows off this functionality here::

  openrave.py --example movehandstraight

Models
------

Added the DARPA RE2 model and updated Care-O-Bot3 and arm models.

ROS
---

Added 3 useful scripts connecting openrave planning to the ROS world. They are all in orrosplanning package:

* ik_openrave.py - uses the openrave ik offering the orrosplanning/IK service

* armplanning_openrave.py - offers arm planning using the orrosplanning/MoveToHandPosition service

* graspplanning_openrave.py - offers finding grasp sets for new objects using with object_manipulation_msgs/GraspPlanning service

Misc
----

* Added convex hull computation command inside grasper plugin so that openrave can convert point clouds into meshes for grasping.

* Added several new python examples: :mod:`.examples.checkconvexdecomposition`, :mod:`.examples.checkvisibility`, :mod:`.examples.fastgrasping`,

Version 0.2.15
==============

Subversion Revision: r1846

Initial Release: 2010/11/20

Core
----

* All user data is now derived from UserData class, this allows RTTI to be used making type casts safe.

* Added a global openrave state that manages environments, environments now have unique ids.

* Added OPENRAVE_DATABASE environment variable to allow users to specify multiple database directories different from ~/.openrave.

* Safer destruction of all openrave resources using RaveDestroy, no more segfauls on exit.

Velocities and Physics API
--------------------------

* Cleaned up velocity functions in the physics engine (interface is simpler). KinBody class now converts joint velocities to link velocities (and vice versa) internally. All joint velocity functions have been removed from the physics engine interface, ie only link velocity functions are offered. Link velocities always point to the link's coordinate system origin (not the center of mass).

* Setting velocity behaves similar to setting dof values. the default physics engine now stores velocities (it did not before).

* Some discussion for these changes can be found in `this ticket <http://sourceforge.net/apps/trac/openrave/ticket/69>`_.

Controller API
--------------

* Controller interface cleaning up, setting a controller on a robot now requires the degrees of freedom that the controller uses to be specified. The controller dof features allows multiple controllers to use the same robot without interfering with each other.

* Added a MultiController class to simplify setting multiple controllers per robot. A C++ example is shown in the ormulticontrol C++ demo:

http://openrave.programmingvision.com/ordocs/en/html/ormulticontrol_8cpp-example.html

ikfast
------

* ikfast can solve more complex kinematics requiring conic section intersections or 6th degree polynomial solutions. solving equations is now faster and more accurate (internal precision is to 30 decimal digits).

* ikfast supports a new lookat type.

* PR2 IK is pre-generated.

Sensors
-------

* Added many new sensor types (Odometry/Tactle) and exporting them through the python interface.

* One sensor can support multiple sensor data (ie Odometry+Tactile+IMU).

Other
-----

* Viewer graph handles allow changing transformation and showing/hiding.

* Major upgrades on collada reader extending robot-specific information (more on this in a future email once writer is done).

Version 0.2.13
==============

Subversion Revision: r1756

Initial Release: 2010/10/04

Core
----

Separates the global OpenRAVE state from the environment state. The main reason for this move was for better management of multiple environments and for a new upcoming ROSEnvironment class that will integrate better with the ROS package file system.

More specifically, the new global state

* manages plugins/interfaces

* allows users to better manage multiple environments

* manages debug levels

* fixes many race conditions by organizing destruction order of all global resources.

* allows destruction of entire OpenRAVE state and all resources using a single call: RaveDestroy. These changes fix all thrown exceptions when a program exits.

* OpenRAVE is initialized by first calling RaveInitialize, independent of the environment.

All the global functions are prefixed with Rave*.

Version 0.2.12
==============

Subversion Revision: r1736

Initial Release: 2010/09/16

Core
----

* Destruction order has been cleaned up. Before, openrave would freeze up when locking the environment in a Destroy method, now it doesn't.

* RemoveKinBody/RemoveProblem/RemoveSensor are all handled now by one :meth:`.Environment.Remove`

Sensors
-------

* A sensor can be added into the environment without a robot using :meth:`.Enviornment.AddSensor`

* All the sensors in the environment can be queried using Environment.GetSensors, this returns all
  sensors attached to all the robots and all the environment sensors. Individual sensors can be
  queried by name using :meth:`.Environment.GetSensor`.

* Can now store sensor parameters in side \*.sensor.xml files and include them from a parent xml file
  using the file="..." attribute. This applies to all interface types, not just sensors. `Here's a tutorial <http://openrave.programmingvision.com/wiki/index.php/Format:XML#Sensor>`_.

* Added IMU sensor definitions

* Cloning treats sensors separately now. In order to clone sensors (robot+environment), the Clone_Sensors option has to be specified. The definitions of the robot attached sensors are still cloned, but not the internal interfaces.

Version 0.2.11
==============

Subversion Revision: r1689

Initial Release: 2010/07/30

Core
----

Every interface now has a :meth:`.InterfaceBase.SendCommand` function

Robot
-----

* iksolver methods in manipulator class were cleaned up. It is now possible to get the pointer using ManipulatorBase::GetIkSolver. and then do ManipulatorBase::GetIkSolver()->SendCommand(...).

Version 0.2.9
=============

Subversion Revision: r1648

Initial Release: 2010/07/23

Core
----

* Cleans up a lot of the interfaces and puts in a consistent documentation system for plugin authors.

* There is now a rave/plugin.h file that helps plugin authors export interfaces much simpler.

* Plugin loading at start-up is now 2x+ faster. Users do not have to worry about having too many plugins in openrave.

* All interfaces (not just problems) now have a RegisterCommand function.

Planning
--------

* A lot of bug fixes on camera visibility planning (VisualFeedback problem)

Kinematics
----------

* Moved methods like GetJointXXX to GetDOFXXX. With some joints having multiple degrees of freedom, the joint indices are not necessarily equal to the DOF indices.

ikfast
------

* IKFast has been greatly improved, the ray inverse kinematics is also working nicely

* It is now possible to use the inversekinematics.py database generator through the ikfast problem instance using :ref:`module-ikfast-loadikfastsolver` command.
