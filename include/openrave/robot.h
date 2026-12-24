// -*- coding: utf-8 -*-
// Copyright (C) 2006-2012 Rosen Diankov <rosen.diankov@gmail.com>
//
// This file is part of OpenRAVE.
// OpenRAVE is free software: you can redistribute it and/or modify
// it under the terms of the GNU Lesser General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.
/** \file   robot.h
    \brief  Base robot and manipulator description.

    Automatically included with \ref openrave.h
 */
#ifndef OPENRAVE_ROBOT_H
#define OPENRAVE_ROBOT_H

namespace OpenRAVE {

/** \brief <b>[interface]</b> A robot is a kinematic body that has attached manipulators, sensors, and controllers. <b>If not specified, method is not multi-thread safe.</b> See \ref arch_robot.
    \ingroup interfaces
 */
class OPENRAVE_API RobotBase : public KinBody
{
public:
    /// \brief holds all user-set manipulator information used to initialize the Manipulator class.
    ///
    /// This is serializable and independent of environment.
    class OPENRAVE_API ManipulatorInfo : public InfoBase
    {
public:
        ManipulatorInfo() {
        }
        bool operator==(const ManipulatorInfo& other) const;
        bool operator!=(const ManipulatorInfo& other) const {
            return !operator==(other);
        }

        void Reset() override;
        void SerializeJSON(rapidjson::Value &value, rapidjson::Document::AllocatorType& allocator, dReal fUnitScale, int options) const override;
        void DeserializeJSON(const rapidjson::Value& value, dReal fUnitScale, int options) override;

        inline const std::string& GetId() const {
            return _id;
        }
        inline const std::string& GetName() const {
            return _name;
        }

        std::string _id; ///< unique id for manipulator info
        std::string _name;
        std::string _sBaseLinkName, _sIkChainEndLinkName, _sEffectorLinkName; ///< name of the base and effector links of the robot used to determine the chain
        Transform _tLocalTool;
        std::vector<int> _vChuckingDirection; ///< used to store the chucking directions from legacy source, such as "chuckingDirections" in "tools", xml/collada file, and user-defined runtime setting. The latest recommended way to define chucking direction is to use the one in GripperInfo.
        Vector _vdirection = Vector(0,0,1);
        std::string _sIkSolverXMLId; ///< xml id of the IkSolver interface to attach
        std::vector<std::string> _vGripperJointNames;   ///< used to store the names of the gripper joints from legacy source, such as "gripperJointNames" in "tools", xml/collada file, and user-defined runtime setting. The latest recommended way to define gripper joint names is to use the one in GripperInfo.
        std::string _grippername; ///< associates the manipulator with a GripperInfo
        std::string _toolChangerConnectedBodyToolName; ///< When this parameter is non-empty, then this manipulator's end effector points to the mounting link of a tool changer system, then all the connected bodies that are mounted on this link become mutually exclusive in the sense that only one can be connected at a time. The value of the parameter targets a tool (manipulator) name inside those related connected bodies to select when the tool changing is complete.
        std::string _toolChangerLinkName; ///< When this parameter is non-empty then this is the link name which all connectedBodies part of the tool changer are expected to be connecting to. If empty, then the tool changer link name will be assumed to be the end-effector link name (_sEffectorLinkName).
        std::vector<std::string> _vRestrictGraspSetNames; ///< When this parameter is non-empty, only grasp sets listed here are applicable for this manipulator.
    };
    typedef boost::shared_ptr<ManipulatorInfo> ManipulatorInfoPtr;
    typedef boost::shared_ptr<ManipulatorInfo const> ManipulatorInfoConstPtr;

    /// \brief Holds the definition of a gripper that can be mounted on the robot.
    class OPENRAVE_API GripperInfo : public InfoBase
    {
public:
        GripperInfo() {
        };
        GripperInfo(const GripperInfo& other) {
            *this = other;
        };
        // need this because of _docGripperInfo
        GripperInfo& operator=(const GripperInfo& other);
        bool operator==(const GripperInfo& other) const {
            return _id == other._id
                   && name == other.name
                   && grippertype == other.grippertype
                   && gripperJointNames == other.gripperJointNames
                   && vChuckingDirections == other.vChuckingDirections
                   && _docGripperInfo == other._docGripperInfo;
        }
        bool operator!=(const GripperInfo& other) const {
            return !operator==(other);
        }

        void Reset() override;
        void SerializeJSON(rapidjson::Value &value, rapidjson::Document::AllocatorType& allocator, dReal fUnitScale, int options) const override;
        void DeserializeJSON(const rapidjson::Value& value, dReal fUnitScale, int options) override;

        inline const std::string& GetId() const {
            return _id;
        }
        inline const std::string& GetName() const {
            return name;
        }

        UpdateFromInfoResult UpdateFromInfo(const GripperInfo& info);

        std::string _id; /// < unique id
        std::string name; ///< unique name
        std::string grippertype; ///< gripper type
        std::vector<std::string> gripperJointNames; ///< names of the gripper joints
        std::vector<int> vChuckingDirections; ///< the normal direction to move joints for the hand to grasp something
        rapidjson::Document _docGripperInfo;  ///< contains entire rapid json document to hold custom parameters
    };
    typedef boost::shared_ptr<GripperInfo> GripperInfoPtr;
    typedef boost::shared_ptr<GripperInfo const> GripperInfoConstPtr;

    /// \brief Defines a chain of joints for an arm and set of joints for a gripper. Simplifies operating with them.
    class OPENRAVE_API Manipulator : public boost::enable_shared_from_this<Manipulator>
    {
public:
        Manipulator(RobotBasePtr probot, const ManipulatorInfo& info);
        Manipulator(const Manipulator &r);

        /// \brief can switch the underyling robot
        Manipulator(RobotBasePtr probot, boost::shared_ptr<Manipulator const> r);

        ~Manipulator();

        /// \brief return a serializable info holding everything to initialize a manipulator
        inline const ManipulatorInfo& GetInfo() const {
            return _info;
        }

        inline const ManipulatorInfo& UpdateAndGetInfo() {
            UpdateInfo();
            return GetInfo();
        }

        void UpdateInfo();

        /// \brief similar to GetInfo, but creates a copy of an up-to-date info, safe for caller to manipulate
        void ExtractInfo(RobotBase::ManipulatorInfo& info) const;

        /// \brief update Manipulator according to new ManipulatorInfo, returns false if update cannot be performed and requires InitFromInfo
        UpdateFromInfoResult UpdateFromInfo(const RobotBase::ManipulatorInfo& info);

        /// \brief Return the transformation of the manipulator frame
        ///
        /// The manipulator frame is defined by the the end effector link position * GetLocalToolTransform()
        /// All inverse kinematics and jacobian queries are specifying this frame.
        Transform GetTransform() const;

        /// \brief return the linear/angular velocity of the manipulator coordinate system
        std::pair<Vector,Vector> GetVelocity() const;

        inline const std::string& GetId() const {
            return _info._id;
        }
        inline const std::string& GetName() const {
            return _info._name;
        }

        /// \brief get robot that manipulator belongs to.
        ///
        /// \param trylock if true then will try to get the parent pointer and return empty pointer if parent was already destroyed. Otherwise throws an exception if parent is already destroyed. By default this should be
        inline RobotBasePtr GetRobot(bool trylock=false) const {
            if( trylock ) {
                return __probot.lock();
            }
            else {
                return RobotBasePtr(__probot);
            }
        }

        /// \brief Sets the ik solver and initializes it with the current manipulator.
        ///
        /// Due to complications with translation,rotation,direction,and ray ik,
        /// the ik solver should take into account the grasp transform (_info._tLocalTool) internally.
        /// The actual ik primitives are transformed into the base frame only.
        bool SetIkSolver(IkSolverBasePtr iksolver);

        /// \brief Returns the currently set ik solver
        IkSolverBasePtr GetIkSolver() const;

        /// \brief the base used for the iksolver
        inline LinkPtr GetBase() const {
            return __pBase;
        }

        /// \brief optional, the end link (used to define the end of the iksolver kinematic chain when different from end effector)
        inline LinkPtr GetIkChainEndLink() const {
            return __pIkChainEndLink;
        }

        /// \brief the end effector link (used to define workspace distance)
        inline LinkPtr GetEndEffector() const {
            return __pEffector;
        }

        inline const std::string& GetGripperName() const {
            return _info._grippername;
        }

        inline const std::string& GetToolChangerConnectedBodyToolName() const {
            return _info._toolChangerConnectedBodyToolName;
        }

        /// \brief If the current manipulator is also a tool changer, then returns the tool changer link name. If empty, return the end effector link name
        ///
        /// A manipulator is a tool changer if toolChangerConnectedBodyToolName is not empty.
        inline const std::string& GetToolChangerLinkName() const {
            if( _info._toolChangerConnectedBodyToolName.empty() ) {
                // toolname is empty, so not a tool changer, just return an empty string
                return _info._toolChangerConnectedBodyToolName;
            }
            else {
                return _info._toolChangerLinkName.empty() ? _info._sEffectorLinkName : _info._toolChangerLinkName;
            }
        }

        inline const std::vector<std::string>& GetRestrictGraspSetNames() const {
            return _info._vRestrictGraspSetNames;
        }

        /// \brief Release all bodies grabbed by the end effector of this manipualtor
        void ReleaseAllGrabbed() {
            RobotBasePtr probot(__probot);
            probot->ReleaseAllGrabbedWithLink(*__pEffector);
        }

        /// \brief Return transform with respect to end effector defining the grasp coordinate system
        inline const Transform& GetLocalToolTransform() const {
            return _info._tLocalTool;
        }

        /// \brief Sets the local tool transform with respect to the end effector link.
        ///
        /// Because this call will change manipulator hash, it resets the loaded IK and sends the Prop_RobotManipulatorTool message.
        void SetLocalToolTransform(const Transform& t);

        /// \brief new name for manipulator
        ///
        /// \throw openrave_exception if name is already used in another manipulator
        void SetName(const std::string& name);

        /// \brief Gripper indices of the joints that the  manipulator controls.
        inline const std::vector<int>& GetGripperIndices() const {
            return __vgripperdofindices;
        }

        /// \brief Return the indices of the DOFs of the manipulator, which are used for inverse kinematics.
        ///
        /// Usually the DOF indices of the chain from pBase to pEndEffector
        inline const std::vector<int>& GetArmIndices() const {
            return __varmdofindices;
        }

        /// \brief returns the number of DOF for the arm indices. Equivalent to GetArmIndices().size()
        int GetArmDOF() const;

        /// \brief returns the number of DOF for the gripper indices. Equivalent to GetGripperIndices().size()
        int GetGripperDOF() const;

        inline const std::vector<int>& GetChuckingDirection() const {
            return __vChuckingDirection;
        }

        /// \brief Sets the local tool direction with respect to the end effector link.
        ///
        /// Because this call will change manipulator hash, it resets the loaded IK and sends the Prop_RobotManipulatorTool message.
        void SetLocalToolDirection(const Vector& direction);

        /// \brief direction of palm/head/manipulator used for approaching. defined inside the manipulator/grasp coordinate system
        inline const Vector& GetLocalToolDirection() const {
            return _info._vdirection;
        }

        /// \brief returns the current values of the manipulator arm.
        ///
        /// Aquivalent to GetRobot()->GetDOFValues(v, GetArmIndices())
        void GetArmDOFValues(std::vector<dReal>& v) const;

        /// \brief returns the current values of the manipulator gripper
        ///
        /// Aquivalent to GetRobot()->GetDOFValues(v, GetGripperIndices())
        void GetGripperDOFValues(std::vector<dReal>& v) const;

        /// \brief Find a close solution to the current robot's joint values.
        ///
        /// The function is a wrapper around the IkSolver interface.
        /// Note that the solution returned is not guaranteed to be the closest solution. In order to compute that, will have to
        /// compute all the ik solutions using FindIKSolutions.
        /// \param param The transformation of the end-effector in the global coord system
        /// \param solution Will be of size GetArmIndices().size() and contain the best solution
        /// \param[in] filteroptions A bitmask of \ref IkFilterOptions values controlling what is checked for each ik solution.
        /// \return true if there is a valid ik solution.
        bool FindIKSolution(const IkParameterization& param, std::vector<dReal>& solution, int filteroptions) const;
        bool FindIKSolution(const IkParameterization& param, const std::vector<dReal>& vFreeParameters, std::vector<dReal>& solution, int filteroptions) const;
        bool FindIKSolution(const IkParameterization& param, int filteroptions, IkReturnPtr ikreturn, IkFailureAccumulatorBasePtr paccumulator = nullptr) const;
        bool FindIKSolution(const IkParameterization& param, const std::vector<dReal>& vFreeParameters, int filteroptions, IkReturnPtr ikreturn, IkFailureAccumulatorBasePtr paccumulator = nullptr) const;

        /// \brief Find all the IK solutions for the given end effector transform
        ///
        /// \param param The transformation of the end-effector in the global coord system
        /// \param solutions An array of all solutions, each element in solutions is of size GetArmIndices().size()
        /// \param[in] filteroptions A bitmask of \ref IkFilterOptions values controlling what is checked for each ik solution.
        /// \return true if there is at least one valid ik solution.
        bool FindIKSolutions(const IkParameterization& param, std::vector<std::vector<dReal> >& solutions, int filteroptions) const;
        bool FindIKSolutions(const IkParameterization& param, const std::vector<dReal>& vFreeParameters, std::vector<std::vector<dReal> >& solutions, int filteroptions) const;
        bool FindIKSolutions(const IkParameterization& param, int filteroptions, std::vector<IkReturnPtr>& vikreturns, IkFailureAccumulatorBasePtr paccumulator = nullptr) const;
        bool FindIKSolutions(const IkParameterization& param, const std::vector<dReal>& vFreeParameters, int filteroptions, std::vector<IkReturnPtr>& vikreturns, IkFailureAccumulatorBasePtr paccumulator = nullptr) const;

        /** \brief returns the parameterization of a given IK type for the current manipulator position.

            Ideally pluging the returned ik parameterization into FindIkSolution should return the a manipulator configuration
            such that a new call to GetIkParameterization returns the same values. In other words:
            \code
            ikparam = manip->GetIkParameterization(iktype);
            ... move robot
            std::vector<dReal> sol;
            if( FindIKSolution(ikparam,sol, filteroptions) ) {
                manip->GetRobot()->SetActiveDOFs(manip->GetArmIndices());
                manip->GetRobot()->SetActiveDOFValues(sol);
                BOOST_ASSERT( dist(manip->GetIkParameterization(iktype), ikparam) <= epsilon );
            }
            \endcode
            \param iktype the type of parameterization to request
            \param inworld if true will return the parameterization in the world coordinate system, otherwise in the base link (\ref GetBase()) coordinate system
         */
        IkParameterization GetIkParameterization(IkParameterizationType iktype, bool inworld=true) const;

        /** \brief returns a full parameterization of a given IK type for the current manipulator position using an existing IkParameterization as the seed.

            Custom data is copied to the new parameterization. Furthermore, some IK types like Lookat3D and TranslationLocalGlobal6D set constraints in the global coordinate system of the manipulator. Because these values are not stored in manipulator itself, they have to be passed in through an existing IkParameterization.
            Ideally pluging the returned ik parameterization into FindIkSolution should return the a manipulator configuration
            such that a new call to GetIkParameterization returns the same values.
            \param ikparam The parameterization to use as seed.
            \param inworld if true will return the parameterization in the world coordinate system, otherwise in the base link (\ref GetBase()) coordinate system
         */
        IkParameterization GetIkParameterization(const IkParameterization& ikparam, bool inworld=true) const;

        /// \brief Get all child joints of the manipulator starting at the pEndEffector link
        void GetChildJoints(std::vector<JointPtr>& vjoints) const;

        /// \brief Get all child DOF indices of the manipulator starting at the pEndEffector link
        void GetChildDOFIndices(std::vector<int>& vdofndices) const;

        /// \brief returns true if a link is part of the child links of the manipulator.
        ///
        /// The child links do not include the arm links.
        bool IsChildLink(LinkConstPtr plink) const RAVE_DEPRECATED {
            return IsChildLink(*plink);
        }
        bool IsChildLink(const KinBody::Link& link) const;

        /// \brief Get all child links of the manipulator starting at pEndEffector link.
        ///
        /// The child links do not include the arm links.
        void GetChildLinks(std::vector<LinkPtr>& vlinks) const;

        /** \brief Get all links that are independent of the arm and gripper joints

            In other words, returns all links not on the path from the base to the end effector and not children of the end effector. The base and all links rigidly attached to it are also returned.
         */
        void GetIndependentLinks(std::vector<LinkPtr>& vlinks) const;

        /** \brief Checks collision with only the gripper and the rest of the environment with the current link transforms. Ignores disabled links.

            \param[out] report [optional] collision report
            \return true if a collision occurred
         */
        bool CheckEndEffectorCollision(CollisionReportPtr report = CollisionReportPtr()) const;

        /** \brief Checks collision with only the gripper and the rest of the environment given a new end-effector transform. Ignores disabled links.

            \param[in] tEE the end effector transform
            \param[out] report [optional] collision report
            \return true if a collision occurred
         */
        bool CheckEndEffectorCollision(const Transform& tEE, CollisionReportPtr report = CollisionReportPtr()) const;

        /** \brief Checks collision with only the gripper and a specified body given a new end-effector transform. Ignores disabled links.

            \param[in] tEE the end effector transform
            \param[in] pbody the body to be checked
            \param[out] report [optional] collision report
            \return true if a collision occurred
         */
        bool CheckEndEffectorCollision(const Transform& tEE, KinBodyConstPtr pbody, CollisionReportPtr report = CollisionReportPtr()) const;

        /** \brief Checks self-collision with only the gripper with the rest of the robot. Ignores disabled links.

            \param[out] report [optional] collision report
            \param[in] bIgnoreManipulatorLinks if true, then will ignore any links that can potentially move because of manipulator moving.
            \return true if a collision occurred
         */
        bool CheckEndEffectorSelfCollision(CollisionReportPtr report = CollisionReportPtr(), bool bIgnoreManipulatorLinks=false) const;

        /** \brief Checks self-collision with only the gripper given its end-effector transform with the rest of the robot. Ignores disabled links.

            \param tEE the end effector transform
            \param[out] report [optional] collision report
            \param[in] bIgnoreManipulatorLinks if true, then will ignore any links that can potentially move because of manipulator moving.
            \return true if a collision occurred
         */
        bool CheckEndEffectorSelfCollision(const Transform& tEE, CollisionReportPtr report = CollisionReportPtr(), bool bIgnoreManipulatorLinks=false) const;

        /** \brief Checks environment collisions with only the gripper given an IK parameterization of the gripper.

            Some IkParameterizations can fully determine the gripper 6DOF location. If the type is Transform6D or the manipulator arm DOF <= IkParameterization DOF, then this would be possible. In the latter case, an ik solver is required to support the ik parameterization.
            \param[in] ikparam the ik parameterization determining the gripper transform
            \param[inout] report [optional] collision report
            \param[in] numredundantsamples If > 0, will check collision using the full redundant degree of freedom of the IkParameterization. For example, if ikparam is IKP_TranslationDirection5D, then there's 1 degree of freedom around the axis. The manipulator will have numredundantsamples samples around this degree of freedom, and check each one. If == 0, then will use the manipulator's IK solver to get the end effector transforms to sample.
            \return true if a collision occurred
            /// \throw openrave_exception if the gripper location cannot be fully determined from the passed in ik parameterization.
         */
        bool CheckEndEffectorCollision(const IkParameterization& ikparam, CollisionReportPtr report = CollisionReportPtr(), int numredundantsamples=0) const;

        /** \brief Checks collisions between the gripper given an IK parameterization of the gripper and a specified body

            Some IkParameterizations can fully determine the gripper 6DOF location. If the type is Transform6D or the manipulator arm DOF <= IkParameterization DOF, then this would be possible. In the latter case, an ik solver is required to support the ik parameterization.
            \param[in] ikparam the ik parameterization determining the gripper transform
            \param[in] pbody the body to be checked
            \param[inout] report [optional] collision report
            \param[in] numredundantsamples If > 0, will check collision using the full redundant degree of freedom of the IkParameterization. For example, if ikparam is IKP_TranslationDirection5D, then there's 1 degree of freedom around the axis. The manipulator will have numredundantsamples samples around this degree of freedom, and check each one. If == 0, then will use the manipulator's IK solver to get the end effector transforms to sample.
            \return true if a collision occurred
            /// \throw openrave_exception if the gripper location cannot be fully determined from the passed in ik parameterization.
         */
        bool CheckEndEffectorCollision(const IkParameterization& ikparam, KinBodyConstPtr pbody, CollisionReportPtr report = CollisionReportPtr(), int numredundantsamples=0) const;

        /** \brief Checks self-collisions with only the gripper given an IK parameterization of the gripper.

            Some IkParameterizations can fully determine the gripper 6DOF location. If the type is Transform6D or the manipulator arm DOF <= IkParameterization DOF, then this would be possible. In the latter case, an ik solver is required to support the ik parameterization.
            \param ikparam the ik parameterization determining the gripper transform
            \param[in] numredundantsamples see CheckEndEffectorCollision
            \param[out] report [optional] collision report
            \param[in] bIgnoreManipulatorLinks if true, then will ignore any links that can potentially move because of manipulator moving.
            \return true if a collision occurred
            /// \throw openrave_exception if the gripper location cannot be fully determined from the passed in ik parameterization.
         */
        bool CheckEndEffectorSelfCollision(const IkParameterization& ikparam, CollisionReportPtr report = CollisionReportPtr(), int numredundantsamples=0, bool bIgnoreManipulatorLinks=false) const;

        /** \brief Checks collision with the environment with all the independent links of the robot. Ignores disabled links.

            \param[out] report [optional] collision report
            \return true if a collision occurred
         */
        bool CheckIndependentCollision(CollisionReportPtr report = CollisionReportPtr()) const;

        /** \brief Checks collision with a target body and all the independent links of the robot. Ignores disabled links.

            \param[in] the body to check the independent links with
            \param[out] report [optional] collision report
            \return true if a collision occurred
         */
        //bool CheckIndependentCollision(KinBodyConstPtr body, CollisionReportPtr report = CollisionReportPtr()) const;

        /// \brief return true if the body is being grabbed by any link on this manipulator
        bool IsGrabbing(KinBodyConstPtr body) const RAVE_DEPRECATED {
            return IsGrabbing(*body);
        }
        bool IsGrabbing(const KinBody &body) const;

        /// \brief computes the jacobian of the manipulator arm indices of the current manipulator frame world position.
        ///
        /// The manipulator frame is computed from Manipulator::GetTransform()
        void CalculateJacobian(std::vector<dReal>& jacobian) const;

        /// \brief calls std::vector version of CalculateJacobian internally, a little inefficient since it copies memory
        void CalculateJacobian(boost::multi_array<dReal,2>& jacobian) const;

        /// \brief computes the quaternion jacobian of the manipulator arm indices from the current manipulator frame rotation.
        void CalculateRotationJacobian(std::vector<dReal>& jacobian) const;

        /// \brief calls std::vector version of CalculateRotationJacobian internally, a little inefficient since it copies memory
        void CalculateRotationJacobian(boost::multi_array<dReal,2>& jacobian) const;

        /// \brief computes the angule axis jacobian of the manipulator arm indices.
        void CalculateAngularVelocityJacobian(std::vector<dReal>& jacobian) const;

        /// \brief calls std::vector version of CalculateAngularVelocityJacobian internally, a little inefficient since it copies memory
        void CalculateAngularVelocityJacobian(boost::multi_array<dReal,2>& jacobian) const;

        /// \brief return a copy of the configuration specification of the arm indices
        ///
        /// Note that the return type is by-value, so should not be used in iteration
        ConfigurationSpecification GetArmConfigurationSpecification(const std::string& interpolation="") const;

        /// \brief return a copy of the configuration specification of this arm under a particular IkParameterizationType
        ///
        /// Note that the return type is by-value, so should not be used in iteration
        ConfigurationSpecification GetIkConfigurationSpecification(IkParameterizationType iktype, const std::string& interpolation="") const;

        /// \brief hashes the state of the manipulator. If options & SO_InverseKinematics, then use iktype
        void DigestHash(HashContext& hash, int options, IkParameterizationType iktype = IKP_None) const;

        /// \brief Return hash of just the manipulator definition.
        const std::string& GetStructureHash() const;

        /// \brief Return hash of all kinematics information of just the manipulator
        ///
        /// This includes joint axes, joint positions, and final grasp transform. Hash is used to cache the solvers.
        const std::string& GetKinematicsStructureHash() const;

        /// \brief Return hash of the information necessary to compute a certain ik
        ///
        /// This includes joint axes, joint positions, and final grasp transform. Hash is used to cache the solvers.
        const std::string& GetInverseKinematicsStructureHash(IkParameterizationType iktype) const;

protected:
        /// \brief compute internal information from user-set info
        void _ComputeInternalInformation();
        /// \brief check end-effector collision with the given end-effector transform and with the specified body. if pbody is null, check with the environment.
        bool _CheckEndEffectorCollision(const Transform& tEE, KinBodyConstPtr pbody, CollisionReportPtr report) const;
        /// \brief check end-effector collision with the given ikparam and the specified body. if pbody is null, check with the environment.
        bool _CheckEndEffectorCollision(const IkParameterization& ikparam, KinBodyConstPtr pbody, CollisionReportPtr report, int numredundantsamples) const;

        ManipulatorInfo _info; ///< user-set information
private:
        RobotBaseWeakPtr __probot;
        LinkPtr __pBase, __pIkChainEndLink, __pEffector; ///< contains weak links to robot
        std::vector<int> __vgripperdofindices, __varmdofindices;
        ConfigurationSpecification __armspec; ///< reflects __varmdofindices
        mutable IkSolverBasePtr __pIkSolver;
        mutable std::string __hashstructure, __hashkinematicsstructure;
        mutable std::map<IkParameterizationType, std::string> __maphashikstructure;
        std::vector<int> __vChuckingDirection; ///< the normal direction to move joints for the hand to grasp something. This is computed in _ComputeInternalInformation based on ManipulatorInfo and GripperInfo, and the latest recommended way to define chucking direction is to use the one in GripperInfo.
        std::vector<std::string> __vGripperJointNames; ///< names of the gripper joints. This is computed in _ComputeInternalInformation based on ManipulatorInfo and GripperInfo, and the latest recommended way to define gripper joint names is to use the one in GripperInfo.

#ifdef RAVE_PRIVATE
#ifdef _MSC_VER
        friend class OpenRAVEXMLParser::ManipulatorXMLReader;
        friend class OpenRAVEXMLParser::RobotXMLReader;
        friend class XFileReader;
#else
        friend class ::OpenRAVEXMLParser::ManipulatorXMLReader;
        friend class ::OpenRAVEXMLParser::RobotXMLReader;
        friend class ::XFileReader;
#endif
#endif
        friend class ColladaReader;
        friend class RobotBase;
    };
    typedef boost::shared_ptr<RobotBase::Manipulator> ManipulatorPtr;
    typedef boost::shared_ptr<RobotBase::Manipulator const> ManipulatorConstPtr;
    typedef boost::weak_ptr<RobotBase::Manipulator> ManipulatorWeakPtr;

    /// \brief holds all user-set attached sensor information used to initialize the AttachedSensor class.
    ///
    /// This is serializable and independent of environment.
    class OPENRAVE_API AttachedSensorInfo : public InfoBase
    {
public:
        AttachedSensorInfo() {
        }
        AttachedSensorInfo(const AttachedSensorInfo& other) {
            *this = other;
        };
        // need this because of _docSensorGeometry
        AttachedSensorInfo& operator=(const AttachedSensorInfo& other) {
            _id = other._id;
            _name = other._name;
            _linkname = other._linkname;
            _trelative = other._trelative;
            _sensorname = other._sensorname;
            _referenceAttachedSensorName = other._referenceAttachedSensorName;
            _sensorMaker = other._sensorMaker;
            _sensorModel = other._sensorModel;
            rapidjson::Document docSensorGeometry;
            if (other._docSensorGeometry.IsObject()) {
                docSensorGeometry.CopyFrom(other._docSensorGeometry, docSensorGeometry.GetAllocator());
            }
            _docSensorGeometry.Swap(docSensorGeometry);
            return *this;
        }
        bool operator==(const AttachedSensorInfo& other) const {
            return _id == other._id
                   && _name == other._name
                   && _linkname == other._linkname
                   && _trelative == other._trelative
                   && _sensorname == other._sensorname
                   && _referenceAttachedSensorName == other._referenceAttachedSensorName
                   && _sensorMaker == other._sensorMaker
                   && _sensorModel == other._sensorModel
                   && _docSensorGeometry == other._docSensorGeometry;
        }
        bool operator!=(const AttachedSensorInfo& other) const {
            return !operator==(other);
        }

        void Reset() override;
        void SerializeJSON(rapidjson::Value& value, rapidjson::Document::AllocatorType& allocator, dReal fUnitScale, int options) const override;
        void DeserializeJSON(const rapidjson::Value& value, dReal fUnitScale, int options) override;

        inline const std::string& GetId() const {
            return _id;
        }
        inline const std::string& GetName() const {
            return _name;
        }

        std::string _id;
        std::string _name;
        std::string _linkname; ///< the robot link that the sensor is attached to
        Transform _trelative;         ///< relative transform of the sensor with respect to the attached link
        std::string _sensorname; ///< name of the sensor interface to create, in other words the sensor type
        std::string _referenceAttachedSensorName; ///< name of another attached sensor in the same robot, that whose data is referenced. This sensor transforms the data in a particular way.
        std::string _sensorMaker; ///< maker name of the sensor
        std::string _sensorModel; ///< model name of the sensor
        rapidjson::Document _docSensorGeometry; ///< the sensor geometry to initialize the sensor with
    };
    typedef boost::shared_ptr<AttachedSensorInfo> AttachedSensorInfoPtr;
    typedef boost::shared_ptr<AttachedSensorInfo const> AttachedSensorInfoConstPtr;

    /// \brief Attaches a sensor to a link on the robot.
    class OPENRAVE_API AttachedSensor : public boost::enable_shared_from_this<AttachedSensor>
    {
public:
        AttachedSensor(RobotBasePtr probot);
        AttachedSensor(RobotBasePtr probot, const AttachedSensor &sensor, int cloningoptions);
        AttachedSensor(RobotBasePtr probot, const AttachedSensorInfo& info);
        ~AttachedSensor();

        inline SensorBasePtr GetSensor() const {
            return _psensor;
        }
        inline LinkPtr GetAttachingLink() const {
            return LinkPtr(pattachedlink);
        }
        inline const Transform& GetRelativeTransform() const {
            return _info._trelative;
        }
        inline Transform GetTransform() const {
            return LinkPtr(pattachedlink)->GetTransform()*_info._trelative;
        }

        /// \brief get robot that manipulator belongs to.
        ///
        /// \param trylock if true then will try to get the parent pointer and return empty pointer if parent was already destroyed. Otherwise throws an exception if parent is already destroyed. By default this should be
        inline RobotBasePtr GetRobot(bool trylock=false) const {
            if( trylock ) {
                return _probot.lock();
            }
            else {
                return RobotBasePtr(_probot);
            }
        }

        inline const std::string& GetId() const {
            return _info._id;
        }
        inline const std::string& GetName() const {
            return _info._name;
        }

        /// retrieves the current data from the sensor
        SensorBase::SensorDataPtr GetData() const;

        void SetRelativeTransform(const Transform& t);

        /// \brief Generate a hash of this structure into the provided hash context
        void DigestHash(HashContext& hash, int options) const;

        /// \brief return hash of the sensor definition
        const std::string& GetStructureHash() const;

        /// \brief Updates several fields in \ref _info depending on the current state of the attached sensor
        ///
        /// \param type the type of sensor geometry that should be updated in _info
        void UpdateInfo(SensorBase::SensorType type=SensorBase::ST_Invalid);

        /// \brief returns the attached sensor info
        ///
        /// \param type the type of sensor geometry that should be updated in _info
        inline const AttachedSensorInfo& UpdateAndGetInfo(SensorBase::SensorType type=SensorBase::ST_Invalid) {
            UpdateInfo(type);
            return _info;
        }

        /// \brief returns the attached sensor info
        inline const AttachedSensorInfo& GetInfo() const {
            return _info;
        }

        /// \brief similar to GetInfo, but creates a copy of an up-to-date info, safe for caller to manipulate
        void ExtractInfo(RobotBase::AttachedSensorInfo& info) const;

        /// \brief update AttachedSensor according to new AttachedSensorInfo, returns false if update cannot be performed and requires InitFromInfo
        UpdateFromInfoResult UpdateFromInfo(const RobotBase::AttachedSensorInfo& info);

private:
        /// \brief compute internal information from user-set info
        void _ComputeInternalInformation();

        AttachedSensorInfo _info; ///< user specified data

        RobotBaseWeakPtr _probot;
        SensorBasePtr _psensor; ///< initialized by _ComputeInternalInformation when added to the environment
        LinkWeakPtr pattachedlink;         ///< the robot link that the sensor is attached to
        SensorBase::SensorDataPtr pdata;         ///< pointer to a preallocated data using psensor->CreateSensorData()
        mutable std::string __hashstructure;
#ifdef RAVE_PRIVATE
#ifdef _MSC_VER
        friend class OpenRAVEXMLParser::AttachedSensorXMLReader;
        friend class OpenRAVEXMLParser::RobotXMLReader;
        friend class XFileReader;
#else
        friend class ::OpenRAVEXMLParser::AttachedSensorXMLReader;
        friend class ::OpenRAVEXMLParser::RobotXMLReader;
        friend class ::XFileReader;
#endif
#endif
        friend class ColladaReader;
        friend class RobotBase;
    };
    typedef boost::shared_ptr<RobotBase::AttachedSensor> AttachedSensorPtr;
    typedef boost::shared_ptr<RobotBase::AttachedSensor const> AttachedSensorConstPtr;
    typedef boost::weak_ptr<RobotBase::AttachedSensor> AttachedSensorWeakPtr;

    /// \brief holds all user-set attached kinbody information used to initialize the AttachedKinBody class.
    ///
    /// This is serializable and independent of environment.
    class OPENRAVE_API ConnectedBodyInfo : public InfoBase
    {
public:
        ConnectedBodyInfo();
        bool operator==(const ConnectedBodyInfo& other) const;
        bool operator!=(const ConnectedBodyInfo& other) const {
            return !operator==(other);
        }

        void Reset() override;
        void SerializeJSON(rapidjson::Value &value, rapidjson::Document::AllocatorType& allocator, dReal fUnitScale, int options) const override;
        void DeserializeJSON(const rapidjson::Value &value, dReal fUnitScale, int options) override;

        /// \brief Updates the infos depending on the robot at the identity and zero position.
        void InitInfoFromBody(RobotBase& robot);

        inline const std::string& GetId() const {
            return _id;
        }
        inline const std::string& GetName() const {
            return _name;
        }

        std::string _id; ///< unique id of the connected body
        std::string _name; ///< the name of the connected body info
        std::string _linkname; ///< the robot link that the body is attached to
        std::string _uri;  //< the uri where the connected body came from. this is used when writing back to the filename.
        Transform _trelative;  ///< relative transform of the body with respect to the attached link. The link transforms are multiplied by the transform of _linkname and _trelative to put them on the real robot.
        std::vector<KinBody::LinkInfoPtr> _vLinkInfos; ///< extracted link infos representing the connected body. The names are the original "desired" names. Should not consider _linkname and _trelative.
        std::vector<KinBody::JointInfoPtr> _vJointInfos; ///< extracted joint infos (inluding passive) representing the connected body. The names are the original "desired" names.
        std::vector<RobotBase::ManipulatorInfoPtr> _vManipulatorInfos; ///< extracted manip infos representing the connected body. The names are the original "desired" names.
        std::vector<RobotBase::AttachedSensorInfoPtr> _vAttachedSensorInfos; ///< extracted sensor infos representing the connected body. The names are the original "desired" names.
        std::vector<RobotBase::GripperInfoPtr> _vGripperInfos; ///< extracted gripper infos representing the connected body. The names are the original "desired" names.
        int8_t _bIsActive; ///< a tri-state describing the state of the connected body. If 1, then connected body is known to be active on the robot. If 0, then known to be non-active. If -1, then the state is unknown, so planning algorithms should be careful . Otherwise do not add it.
    };
    typedef boost::shared_ptr<ConnectedBodyInfo> ConnectedBodyInfoPtr;
    typedef boost::shared_ptr<ConnectedBodyInfo const> ConnectedBodyInfoConstPtr;

    /// \brief Attaches a kinbody to a link on the robot.
    class OPENRAVE_API ConnectedBody : public boost::enable_shared_from_this<ConnectedBody>
    {
public:
        ConnectedBody(RobotBasePtr probot);
        ConnectedBody(RobotBasePtr probot, const ConnectedBody &connectedBody, int cloningoptions);
        ConnectedBody(RobotBasePtr probot, const ConnectedBodyInfo& info);
        ~ConnectedBody();

        /// \brief have the connected body to be added to the robot kinematics. The active level has nothing to do with visibility or enabling of the links.
        ///
        /// Can only be called when robot is not added to the environment
        /// \return true if changed
        bool SetActive(int8_t active);

        /// \brief return true
        int8_t IsActive();

        /// \brief if the connected body is activated and added to the robot, this is a helper functions to enable/disable all the links
        void SetLinkEnable(bool benable);

        /// \brief if the connected body is activated and added to the robot, this is a helper functions to enable/disable all the links
        void SetLinkVisible(bool bvisible);

        /// \brief gets the resolved links added to the robot.
        ///
        /// Has one-to-one correspondence with _info._vLinkInfos
        void GetResolvedLinks(std::vector<KinBody::LinkPtr>& links);

        /// \brief gets the resolved links added to the robot.
        ///
        /// Has one-to-one correspondence with _info._vJointInfos
        void GetResolvedJoints(std::vector<KinBody::JointPtr>& joints);

        /// \brief gets the resolved dummy passive joint added by connected body.
        KinBody::JointPtr GetResolvedDummyPassiveJoint();

        /// \brief gets the resolved links added to the robot.
        ///
        /// Has one-to-one correspondence with _info._vManipulatorInfos
        void GetResolvedManipulators(std::vector<RobotBase::ManipulatorPtr>& manipulators);

        /// \brief gets the resolved links added to the robot.
        ///
        /// Has one-to-one correspondence with _info._vAttachedSensorInfos
        void GetResolvedAttachedSensors(std::vector<RobotBase::AttachedSensorPtr>& attachedSensors);

        /// \brief gets the resolved gripper infos added to the robot.
        ///
        /// Has one-to-one correspondence with _info._vGripperInfos
        void GetResolvedGripperInfos(std::vector<RobotBase::GripperInfoPtr>& gripperInfos);

        inline LinkPtr GetAttachingLink() const {
            return LinkPtr(_pattachedlink);
        }
        inline const Transform& GetRelativeTransform() const {
            return _info._trelative;
        }

        /// \brief return the transform of the base link of the connecting body
        inline Transform GetTransform() const {
            return LinkPtr(_pattachedlink)->GetTransform()*_info._trelative;
        }

        /// \brief get robot that manipulator belongs to.
        ///
        /// \param trylock if true then will try to get the parent pointer and return empty pointer if parent was already destroyed. Otherwise throws an exception if parent is already destroyed. By default this should be
        inline RobotBasePtr GetRobot(bool trylock=false) const {
            if( trylock ) {
                return _pattachedrobot.lock();
            }
            else {
                return RobotBasePtr(_pattachedrobot);
            }
        }

        inline const std::string& GetId() const {
            return _info._id;
        }
        inline const std::string& GetName() const {
            return _info._name;
        }

        /// \brief return hash of the connected body info
        const std::string& GetInfoHash() const;

        /// \brief returns the attached kinbody info
        inline const ConnectedBodyInfo& GetInfo() const {
            return _info;
        }

        /// \brief similar to GetInfo, but creates a copy of an up-to-date info, safe for caller to manipulate
        void ExtractInfo(RobotBase::ConnectedBodyInfo& info) const;

        /// \brief update ConnectedBody according to new ConnectedBodyInfo, returns false if update cannot be performed and requires InitFromInfo
        UpdateFromInfoResult UpdateFromInfo(const RobotBase::ConnectedBodyInfo& info);

        /// \brief returns true if the connected body can provide a manipulator with the specified resolved name. Function works even though connected body is not active
        bool CanProvideManipulator(const std::string& resolvedManipulatorName) const;

private:
        /// \brief A callback function to update _info when the robot's properties change.
        void _UpdateConnectedBodyInfo();

        ConnectedBodyInfo _info; ///< user specified data (to be serialized and saved), should not contain dynamically generated parameters.
        UserDataPtr _updateInfoCallback; ///< callback registered to the robot to update _info whenever the robot properties (such as joint velocity/acceleration limits) change.

        std::string _nameprefix; ///< the name prefix to use for all the resolved link names. Initialized regardless of the active state of the connected body.
        std::string _dummyPassiveJointName; ///< the joint that is used to attach the connected body to the robot link
        KinBody::JointPtr _pDummyJointCache; ///< cached Joint used for _dummyPassiveJointName
        std::vector< std::pair<std::string, RobotBase::LinkPtr> > _vResolvedLinkNames; ///< for every entry in _info._vLinkInfos, the resolved link names added to the robot. Also serves as cache for pointers. Valid if IsActive() != 0.
        std::vector< std::pair<std::string, RobotBase::JointPtr> > _vResolvedJointNames; ///< for every entry in _info._vJointInfos, the resolved link names. Also serves as cache for pointers. Valid if IsActive() != 0.
        std::vector< std::pair<std::string, RobotBase::ManipulatorPtr> > _vResolvedManipulatorNames; ///< for every entry in _info._vManipInfos. Also serves as cache for pointers. Valid if IsActive() != 0.
        std::vector< std::pair<std::string, RobotBase::AttachedSensorPtr> > _vResolvedAttachedSensorNames; ///< for every entry in _info._vAttachedSensorResolvedNames. Also serves as cache for pointers. Valid if IsActive() != 0.
        std::vector< std::pair<std::string, RobotBase::GripperInfoPtr> > _vResolvedGripperInfoNames; ///< for every entry in _info._vGripperInfos. Also serves as cache for pointers. Valid if IsActive() != 0.

        RobotBaseWeakPtr _pattachedrobot; ///< the robot that the body is attached to
        LinkWeakPtr _pattachedlink;         ///< the robot link that the body is attached to
        mutable std::string __hashinfo;

        friend class ColladaReader;
        friend class RobotBase;
    };

    typedef boost::shared_ptr<RobotBase::ConnectedBody> ConnectedBodyPtr;
    typedef boost::shared_ptr<RobotBase::ConnectedBody const> ConnectedBodyConstPtr;
    typedef boost::weak_ptr<RobotBase::ConnectedBody> ConnectedBodyWeakPtr;

    /// \brief info structure used to initialize a robot
    class OPENRAVE_API RobotBaseInfo : public KinBodyInfo
    {
public:
        RobotBaseInfo() : KinBodyInfo() {
        }
        bool operator==(const RobotBaseInfo& other) const;
        bool operator!=(const RobotBaseInfo& other) const {
            return !operator==(other);
        }

        void Reset() override;
        void SerializeJSON(rapidjson::Value& value, rapidjson::Document::AllocatorType& allocator, dReal fUnitScale, int options) const override;
        void DeserializeJSON(const rapidjson::Value& value, dReal fUnitScale, int options) override;

        std::vector<ManipulatorInfoPtr> _vManipulatorInfos; ///< list of pointers to ManipulatorInfo
        std::vector<AttachedSensorInfoPtr> _vAttachedSensorInfos; ///< list of pointers to AttachedSensorInfo
        std::vector<ConnectedBodyInfoPtr> _vConnectedBodyInfos; ///< list of pointers to ConnectedBodyInfo
        std::vector<GripperInfoPtr> _vGripperInfos; ///< list of pointers to GripperInfo
protected:
        virtual void _DeserializeReadableInterface(const std::string& id, const rapidjson::Value& value, dReal fUnitScale) override;

    };
    typedef boost::shared_ptr<RobotBaseInfo> RobotBaseInfoPtr;
    typedef boost::shared_ptr<RobotBaseInfo const> RobotBaseInfoConstPtr;

    /// \brief Helper class derived from KinBodyStateSaver to additionaly save robot information.
    class OPENRAVE_API RobotStateSaver : public KinBodyStateSaver
    {
public:
        RobotStateSaver(RobotBasePtr probot, int options = Save_LinkTransformation|Save_LinkEnable|Save_ActiveDOF|Save_ActiveManipulator);
        virtual ~RobotStateSaver();

        /// \brief restore the state
        ///
        /// \param robot if set, will attempt to restore the stored state to the passed in body, otherwise will restore it for the original body.
        /// \throw openrave_exception if the passed in body is not compatible with the saved state, will throw
        virtual void Restore(boost::shared_ptr<RobotBase> robot=boost::shared_ptr<RobotBase>());

        /// \brief release the body state. _pbody will not get restored on destruction
        ///
        /// After this call, it will still be possible to use \ref Restore.
        virtual void Release() override;

protected:
        RobotBasePtr _probot;
        std::vector<int> vactivedofs;
        int affinedofs;
        Vector rotationaxis;
        ManipulatorPtr _pManipActive;
        Transform _tActiveManipLocalTool;
        Vector _vActiveManipLocalDirection;
        IkSolverBasePtr _pActiveManipIkSolver;
        std::vector<Transform> _vtManipsLocalTool;
        std::vector<Vector> _vvManipsLocalDirection;
        std::vector<IkSolverBasePtr> _vpManipsIkSolver;
        std::vector<int8_t> _vConnectedBodyActiveStates; ///< GetConnectedBodyActiveStates
        std::vector<std::string> _vManipsName; ///< name of manipulators in the order other states are stored.
private:
        virtual void _RestoreRobot(boost::shared_ptr<RobotBase> robot);
    };

    typedef boost::shared_ptr<RobotStateSaver> RobotStateSaverPtr;

    virtual ~RobotBase();

    /// \brief Return the static interface type this class points to (used for safe casting).
    static inline InterfaceType GetInterfaceTypeStatic() {
        return PT_Robot;
    }

    virtual void Destroy() override;

    /// \brief initializes a robot with links, joints, manipulators, and sensors
    ///
    /// Calls \ref KinBody::Init(linkinfos, jointinfos) and then adds the robot-specific information afterwards
    /// \param linkinfos information for all the links. Links will be created in this order
    /// \param jointinfos information for all the joints. Joints might be rearranged depending on their mimic properties
    virtual bool Init(const std::vector<LinkInfoConstPtr>& linkinfos, const std::vector<JointInfoConstPtr>& jointinfos, const std::vector<ManipulatorInfoConstPtr>& manipinfos, const std::vector<AttachedSensorInfoConstPtr>& attachedsensorinfos, const std::string& uri=std::string());

    /// \brief initializes a robot with info structure
    virtual bool InitFromRobotInfo(const RobotBaseInfo& info);

    /// \brief Returns the manipulators of the robot
    virtual const std::vector<ManipulatorPtr>& GetManipulators() const;

    /// \brief Returns a manipulator from its name. If no manipulator with that name is present, returns empty pointer.
    virtual ManipulatorPtr GetManipulator(const std::string& name) const;

    virtual const std::vector<AttachedSensorPtr>& GetAttachedSensors() const {
        return _vecAttachedSensors;
    }

    virtual const std::vector<ConnectedBodyPtr>& GetConnectedBodies() const {
        return _vecConnectedBodies;
    }

    virtual const std::vector<GripperInfoPtr>& GetGripperInfos() const {
        return _vecGripperInfos;
    }

    /// \brief Returns a GriperInfo that matches with name
    virtual GripperInfoPtr GetGripperInfo(const std::string& name) const;

    // \brief gets the active states of all connected bodies
    virtual void GetConnectedBodyActiveStates(std::vector<int8_t>& activestates) const;

    /// \brief sets the active states for connected bodies
    ///
    /// \return true if an active state changed
    virtual bool SetConnectedBodyActiveStates(const std::vector<int8_t>& activestates);

    void SetName(const std::string& name) override;

    void SetDOFValues(const std::vector<dReal>& vJointValues, uint32_t checklimits = CLA_CheckLimits, const std::vector<int>& dofindices = std::vector<int>()) override;
    void SetDOFValues(const dReal* pJointValues, int dof, uint32_t checklimits = CLA_CheckLimits, const std::vector<int>& dofindices = std::vector<int>()) override;
    void SetDOFValues(const std::vector<dReal>& vJointValues, const Transform& transbase, uint32_t checklimits = CLA_CheckLimits) override;

    void SetLinkTransformations(const std::vector<Transform>& transforms) override;
    void SetLinkTransformations(const std::vector<Transform>& transforms, const std::vector<dReal>& doflastsetvalues) override;

    bool SetVelocity(const Vector& linearvel, const Vector& angularvel) override;
    void SetDOFVelocities(const std::vector<dReal>& dofvelocities, const Vector& linearvel, const Vector& angularvel,uint32_t checklimits = 1) override;
    void SetDOFVelocities(const std::vector<dReal>& dofvelocities, uint32_t checklimits = 1, const std::vector<int>& dofindices = std::vector<int>()) override;

    /// \see SetTransform
    /// Also transforms the robot and updates the attached sensors and grabbed bodies.
    void SetTransform(const Transform& trans) override;

    /** Methods using the active degrees of freedoms of the robot. Active DOFs are a way for the
        user to specify degrees of freedom of interest for a current execution block. All planners
        by default use the robot's active DOF and active manipultor. For every Get* method, there is
        a corresponding GetActive* method rather than the methods when setting joints.  The active
        DOFs also include affine transfomrations of the robot's base. Affine transformation DOFs can
        be found after the joint DOFs in this order: X, Y, Z, Rotation where rotation can be around
        a specified axis a full 3D rotation.  Usually the affine transforamtion is with respect to
        the first link in the body
        @name Affine DOFs
        @{
     */

    /** \brief Set the joint indices and affine transformation dofs that the planner should use. If \ref DOF_RotationAxis is specified, the previously set axis is used.

        \param dofindices the indices of the original degrees of freedom to use.
        \param affine A bitmask of \ref DOFAffine values
     */
    void SetActiveDOFs(const std::vector<int>& dofindices, int affine = OpenRAVE::DOF_NoTransform);

    /** \brief Set the joint indices and affine transformation dofs that the planner should use. If \ref DOF_RotationAxis is specified, then rotationaxis is set as the new axis.

        \param dofindices the indices of the original degrees of freedom to use.
        \param affine A bitmask of \ref DOFAffine values
        \param rotationaxis if \ref DOF_RotationAxis is specified, pRotationAxis is used as the new axis
     */
    void SetActiveDOFs(const std::vector<int>& dofindices, int affine, const Vector& rotationaxis);
    inline int GetActiveDOF() const {
        return _nActiveDOF >= 0 ? _nActiveDOF : GetDOF();
    }
    inline int GetAffineDOF() const {
        return _nAffineDOFs;
    }

    /// \deprecated (11/10/07)
    inline int GetAffineDOFIndex(DOFAffine dof) const {
        return GetActiveDOFIndices().size()+RaveGetIndexFromAffineDOF(GetAffineDOF(),dof);
    }

    /// \brief return a copy of the configuration specification of the active dofs
    ///
    /// Note that the return type is by-value, so should not be used in iteration
    virtual ConfigurationSpecification GetActiveConfigurationSpecification(const std::string& interpolation="") const;

    /// \brief Return the set of active dof indices of the joints.
    inline const std::vector<int>& GetActiveDOFIndices() const {
        return _nActiveDOF < 0 ? _vAllDOFIndices : _vActiveDOFIndices;
    }

    inline const Vector& GetAffineRotationAxis() const {
        return vActvAffineRotationAxis;
    }
    virtual void SetAffineTranslationLimits(const Vector& lower, const Vector& upper);
    virtual void SetAffineRotationAxisLimits(const Vector& lower, const Vector& upper);
    virtual void SetAffineRotation3DLimits(const Vector& lower, const Vector& upper);

    /// \brief sets the quaternion limits using a starting rotation and the max angle deviation from it.
    ///
    /// \param quatangle quaternion_start * max_angle. acos(q dot quaternion_start) <= max_angle.
    /// If max_angle is 0, then will take the current transform of the robot
    virtual void SetAffineRotationQuatLimits(const Vector& quatangle);
    virtual void SetAffineTranslationMaxVels(const Vector& vels);
    virtual void SetAffineRotationAxisMaxVels(const Vector& vels);
    virtual void SetAffineRotation3DMaxVels(const Vector& vels);
    virtual void SetAffineRotationQuatMaxVels(dReal vels);
    virtual void SetAffineTranslationResolution(const Vector& resolution);
    virtual void SetAffineRotationAxisResolution(const Vector& resolution);
    virtual void SetAffineRotation3DResolution(const Vector& resolution);
    virtual void SetAffineRotationQuatResolution(dReal resolution);
    virtual void SetAffineTranslationWeights(const Vector& weights);
    virtual void SetAffineRotationAxisWeights(const Vector& weights);
    virtual void SetAffineRotation3DWeights(const Vector& weights);
    virtual void SetAffineRotationQuatWeights(dReal weights);

    virtual void GetAffineTranslationLimits(Vector& lower, Vector& upper) const;
    virtual void GetAffineRotationAxisLimits(Vector& lower, Vector& upper) const;
    virtual void GetAffineRotation3DLimits(Vector& lower, Vector& upper) const;

    /// \brief gets the quaternion limits
    ///
    /// \param quatangle quaternion_start * max_angle. acos(q dot quaternion_start) <= max_angle
    inline Vector GetAffineRotationQuatLimits() const {
        return _vRotationQuatLimitStart * _fQuatLimitMaxAngle;
    }
    inline const Vector& GetAffineTranslationMaxVels() const {
        return _vTranslationMaxVels;
    }
    inline const Vector& GetAffineRotationAxisMaxVels() const {
        return _vRotationAxisMaxVels;
    }
    inline const Vector& GetAffineRotation3DMaxVels() const {
        return _vRotation3DMaxVels;
    }
    inline dReal GetAffineRotationQuatMaxVels() const {
        return _fQuatMaxAngleVelocity;
    }
    inline const Vector& GetAffineTranslationResolution() const {
        return _vTranslationResolutions;
    }
    inline const Vector& GetAffineRotationAxisResolution() const {
        return _vRotationAxisResolutions;
    }
    inline const Vector& GetAffineRotation3DResolution() const {
        return _vRotation3DResolutions;
    }
    inline dReal GetAffineRotationQuatResolution() const {
        return _fQuatAngleResolution;
    }
    inline const Vector& GetAffineTranslationWeights() const {
        return _vTranslationWeights;
    }
    inline const Vector& GetAffineRotationAxisWeights() const {
        return _vRotationAxisWeights;
    }
    inline const Vector& GetAffineRotation3DWeights() const {
        return _vRotation3DWeights;
    }
    inline dReal GetAffineRotationQuatWeights() const {
        return _fQuatAngleResolution;
    }

    virtual void SetActiveDOFValues(const std::vector<dReal>& values, uint32_t checklimits=1);
    virtual void GetActiveDOFValues(std::vector<dReal>& v) const;
    virtual void SetActiveDOFVelocities(const std::vector<dReal>& velocities, uint32_t checklimits=1);
    virtual void GetActiveDOFVelocities(std::vector<dReal>& velocities) const;
    virtual void GetActiveDOFLimits(std::vector<dReal>& lower, std::vector<dReal>& upper) const;
    virtual void GetActiveDOFResolutions(std::vector<dReal>& v) const;
    virtual void GetActiveDOFWeights(std::vector<dReal>& v) const;
    virtual void GetActiveDOFVelocityLimits(std::vector<dReal>& v) const;
    virtual void GetActiveDOFAccelerationLimits(std::vector<dReal>& v) const;
    virtual void GetActiveDOFJerkLimits(std::vector<dReal>& v) const;
    virtual void GetActiveDOFHardVelocityLimits(std::vector<dReal>& v) const;
    virtual void GetActiveDOFHardAccelerationLimits(std::vector<dReal>& v) const;
    virtual void GetActiveDOFHardJerkLimits(std::vector<dReal>& v) const;
    virtual void GetActiveDOFMaxJerk(std::vector<dReal>& v) const {
        return GetActiveDOFJerkLimits(v);
    }
    virtual void GetActiveDOFHardMaxVel(std::vector<dReal>& v) const {
        return GetActiveDOFHardVelocityLimits(v);
    }
    virtual void GetActiveDOFHardMaxAccel(std::vector<dReal>& v) const {
        return GetActiveDOFHardAccelerationLimits(v);
    }
    virtual void GetActiveDOFHardMaxJerk(std::vector<dReal>& v) const {
        return GetActiveDOFHardJerkLimits(v);
    }

    /// computes the configuration difference q1-q2 and stores it in q1. Takes into account joint limits and circular joints
    virtual void SubtractActiveDOFValues(std::vector<dReal>& q1, const std::vector<dReal>& q2) const;

    /// \brief sets the active manipulator of the robot
    ///
    /// \param manipname manipulator name
    /// \throw openrave_exception if manipulator not present, will throw an exception
    virtual ManipulatorPtr SetActiveManipulator(const std::string& manipname);
    virtual void SetActiveManipulator(ManipulatorConstPtr pmanip);
    virtual ManipulatorPtr GetActiveManipulator();
    virtual ManipulatorConstPtr GetActiveManipulator() const;

    /// \brief adds a manipulator the list
    ///
    /// Will change the robot structure hash..
    /// \return the new manipulator attached to the robot
    /// \throw openrave_exception If removeduplicate is false and there exists a manipulator with the same name, will throw an exception
    virtual ManipulatorPtr AddManipulator(const ManipulatorInfo& manipinfo, bool removeduplicate=false);

    /// \brief removes a manipulator from the robot list. if successful, returns true
    ///
    /// Will change the robot structure hash..
    /// if the active manipulator is set to this manipulator, it will be set to None afterwards
    virtual bool RemoveManipulator(ManipulatorPtr manip);

    /// \brief attaches a sensor to a link the list
    ///
    /// Will change the robot structure hash.
    /// \return the new attached sensor
    /// \throw openrave_exception If removeduplicate is false and there exists a manipulator with the same name, will throw an exception
    virtual AttachedSensorPtr AddAttachedSensor(const AttachedSensorInfo& attachedsensorinfo, bool removeduplicate=false);

    /// \brief Returns an attached sensor from its name. If no sensor is with that name is present, returns empty pointer.
    virtual AttachedSensorPtr GetAttachedSensor(const std::string& name) const;

    /// \brief tries to remove the attached sensor. If successful, returns true.
    ///
    /// Will change the robot structure hash..
    virtual bool RemoveAttachedSensor(RobotBase::AttachedSensor &attsensor);

    /// \brief adds a connected body to the list
    ///
    /// Will change the robot structure hash.
    /// \return the new connected body
    /// \throw openrave_exception If removeduplicate is false and there exists a manipulator with the same name, will throw an exception
    virtual ConnectedBodyPtr AddConnectedBody(const ConnectedBodyInfo& connectedBodyInfo, bool removeduplicate=false);

    /// \brief get connected body with given name active.
    virtual ConnectedBodyPtr GetConnectedBody(const std::string& name) const;

    /// \brief tries to remove the connected body. If successful, returns true.
    ///
    /// Will change the robot structure hash..
    virtual bool RemoveConnectedBody(RobotBase::ConnectedBody &connectedBody);

    /// \brief adds a GripperInfo to the list
    ///
    /// \throw openrave_exception If removeduplicate is false and there exists a manipulator with the same name, will throw an exception
    /// \return true if added a new gripper
    virtual bool AddGripperInfo(GripperInfoPtr gripperinfo, bool removeduplicate=false);

    /// \brief removes a gripper from the robot list. if successful, returns true
    virtual bool RemoveGripperInfo(const std::string& name);

    /** \brief Calculates the translation jacobian with respect to a link.

        Calculates the partial differentials for the active degrees of freedom that in the path from the root node to _veclinks[index]
        (doesn't touch the rest of the values).
        \param mjacobian a 3 x ActiveDOF matrix
     */
    virtual void CalculateActiveJacobian(int index, const Vector& offset, std::vector<dReal>& jacobian) const;
    virtual void CalculateActiveJacobian(int index, const Vector& offset, boost::multi_array<dReal,2>& jacobian) const;

    virtual void CalculateActiveRotationJacobian(int index, const Vector& qInitialRot, std::vector<dReal>& jacobian) const;
    virtual void CalculateActiveRotationJacobian(int index, const Vector& qInitialRot, boost::multi_array<dReal,2>& jacobian) const;


    /** Calculates the angular velocity jacobian of a specified link about the axes of world coordinates.

        \param index of the link that the rotation is attached to
        \param mjacobian 3x(num ACTIVE DOF) matrix
     */
    virtual void CalculateActiveAngularVelocityJacobian(int index, std::vector<dReal>& jacobian) const;
    virtual void CalculateActiveAngularVelocityJacobian(int index, boost::multi_array<dReal,2>& jacobian) const;

    virtual const std::vector<int>& GetNonAdjacentLinks(int adjacentoptions=0) const override;

    /// \brief \ref KinBody::SetNonCollidingConfiguration, also regrabs all bodies
    virtual void SetNonCollidingConfiguration() override;

    //@}

    /** A grabbed body becomes part of the robot and its relative pose with respect to a robot's
        link will be fixed. KinBody::_AttachBody is called for every grabbed body in order to make
        the grabbed body a part of the robot. Once grabbed, the inter-collisions between the robot
        and the body are regarded as self-collisions; any outside collisions of the body and the
        environment are regarded as environment collisions with the robot.
        @name Grabbing Bodies
        @{
     */

    /** \brief Grab the body with the specified link.

        \param[in] body the body to be grabbed
        \param[in] pRobotLinkToGrabWith the link of this robot that will perform the grab
        \param[in] setRobotLinksToIgnore Additional robot link indices that collision checker ignore
        when checking collisions between the grabbed body and the robot.
        \param[in] rGrabbedUserData custom data to keep in Grabbed
        \param[in] grippername the name of the gripper that is grabbing the body
        \return true if successful and body is grabbed.
     */
    bool Grab(KinBodyPtr body, LinkPtr pRobotLinkToGrabWith, const std::set<int>& setRobotLinksToIgnore, const rapidjson::Value& rGrabbedUserData, const std::string& grippername=std::string()) override;

    /** \brief Grab the body with the specified link.

        \param[in] body the body to be grabbed
        \param[in] pBodyLinkToGrabWith the link of this body that will perform the grab
        \param[in] setIgnoreBodyLinkNames Additional body link names that collision checker ignore
        when checking collisions between the grabbed body and the body.
        \param[in] rGrabbedUserData custom data to keep in Grabbed
        \param[in] grippername the name of the gripper that is grabbing the body
        \return true if successful and body is grabbed.
     */
    bool Grab(KinBodyPtr body, LinkPtr pBodyLinkToGrabWith, const std::set<std::string>& setIgnoreBodyLinkNames, const rapidjson::Value& rGrabbedUserData, const std::string& grippername=std::string()) override;

    /** \brief Grab a body with the specified link.

        \param[in] body the body to be grabbed
        \param[in] pRobotLinkToGrabWith the link of this robot that will perform the grab
        \param[in] rGrabbedUserData custom data to keep in Grabbed
        \param[in] grippername the name of the gripper that is grabbing the body
        \return true if successful and body is grabbed/
     */
    bool Grab(KinBodyPtr body, LinkPtr pRobotLinkToGrabWith, const rapidjson::Value& rGrabbedUserData, const std::string& grippername=std::string()) override;

    /** \brief Grabs the body with the active manipulator's end effector.

        \param[in] body the body to be grabbed
        \param[in] setRobotLinksToIgnore Additional robot link indices that collision checker ignore
        when checking collisions between the grabbed body and the robot.
        \param[in] rGrabbedUserData custom data to keep in Grabbed
        \param[in] grippername the name of the gripper that is grabbing the body
        \return true if successful and body is grabbed
     */
    virtual bool Grab(KinBodyPtr body, const std::set<int>& setRobotLinksToIgnore, const rapidjson::Value& rGrabbedUserData, const std::string& grippername=std::string());

    /** \brief Grabs the body with the active manipulator's end effector.

        \param[in] body the body to be grabbed
        \param[in] setIgnoreBodyLinkNames Additional body link names that collision checker ignore
        when checking collisions between the grabbed body and the body.
        \param[in] rGrabbedUserData custom data to keep in Grabbed
        \param[in] grippername the name of the gripper that is grabbing the body
        \return true if successful and body is grabbed
     */
    virtual bool Grab(KinBodyPtr body, const std::set<std::string>& setIgnoreBodyLinkNames, const rapidjson::Value& rGrabbedUserData, const std::string& grippername=std::string());

    /** \brief Grabs the body with the active manipulator's end effector.

        \param[in] body the body to be grabbed
        \param[in] rGrabbedUserData custom data to keep in Grabbed
        \param[in] grippername the name of the gripper that is grabbing the body
        \return true if successful and body is grabbed
     */
    virtual bool Grab(KinBodyPtr body, const rapidjson::Value& rGrabbedUserData, const std::string& grippername=std::string());

    //@}

    /** \brief Simulate the robot and update the grabbed bodies and attached sensors

        Do not call SimulationStep for the attached sensors in this function.
     */
    virtual void SimulationStep(dReal fElapsedTime) override;

    /// does not clone the grabbed bodies since it requires pointers from other bodies (that might not be initialized yet)
    virtual void Clone(InterfaceBaseConstPtr preference, int cloningoptions) override;

    /// \return true if this body is derived from RobotBase
    bool IsRobot() const override {
        return true;
    }

    /// \brief Generate a hash of this structure into the provided hash context
    void DigestHash(HashContext& hash, int options) const override;

    /// A md5 hash unique to the particular robot structure that involves manipulation and sensing components
    /// The serialization for the attached sensors will not involve any sensor specific properties (since they can change through calibration)
    virtual const std::string& GetRobotStructureHash() const;

    /// \brief gets the robot controller
    virtual ControllerBasePtr GetController() const {
        return ControllerBasePtr();
    }

    /// \brief set a controller for a robot
    /// \param pController - if NULL, sets the controller of this robot to NULL. otherwise attemps to set the controller to this robot.
    /// \param args - the argument list to pass when initializing the controller
    virtual bool SetController(ControllerBasePtr controller, const std::vector<int>& dofindices, int nControlTransformation);

    inline RobotBasePtr shared_robot() {
        return boost::static_pointer_cast<RobotBase>(shared_from_this());
    }
    inline RobotBaseConstPtr shared_robot_const() const {
        return boost::static_pointer_cast<RobotBase const>(shared_from_this());
    }

    /// \brief similar to GetInfo, but creates a copy of an up-to-date info, safe for caller to manipulate
    virtual void ExtractInfo(RobotBaseInfo& info, ExtractInfoOptions options);

    /// \brief update RobotBase according to new RobotBaseInfo, returns false if update cannot be performed and requires InitFromInfo
    virtual UpdateFromInfoResult UpdateFromRobotInfo(const RobotBaseInfo& info);

    /// \brief Check collision at the configuration predicted from the given velocity.
    ///
    /// \param[in] vDOFPositions : current DOF values corresponding to vDOFIndices.
    /// \param[in] vDOFVelocities : DOF velocities used to predict the future configuration.
    /// \param[in] vDOFIndices : DOF indices that vDOFPositions and vDOFVelocities correspond to.
    /// \param[in] vSafetyGeometryBodies : if non-empty, restrict collision checking to these bodies.
    /// \param[in] vSafetyGeometryGroups : safety geometry groups to check. if empty, GetSafetyGeometryGroups of this robot.
    /// \return true if the predicted configuration is in collision. By default, true if ComputeVelocityPredictedSafeSpeedMult is less than 1.
    virtual bool CheckVelocityPredictedCollision(const std::vector<dReal>& vDOFPositions,
                                                 const std::vector<dReal>& vDOFVelocities,
                                                 const std::vector<int>& vDOFIndices,
                                                 const std::vector<OpenRAVE::KinBodyConstPtr>& vSafetyGeometryBodies,
                                                 const std::vector<std::string>& vSafetyGeometryGroups)
    {
        return ComputeVelocityPredictedSafeSpeedMult(vDOFPositions, vDOFVelocities, vDOFIndices, vSafetyGeometryBodies, vSafetyGeometryGroups, 1) < 1;
    }

    /// \brief Compute the largest speed mult, such that the configurations predicted from the velocities scaled by any speed mult up to it are collision free.
    ///
    /// \param[in] vDOFPositions : current DOF values corresponding to vDOFIndices.
    /// \param[in] vDOFVelocities : DOF velocities at the speed mult 1.
    /// \param[in] vDOFIndices : DOF indices that vDOFPositions and vDOFVelocities correspond to.
    /// \param[in] vSafetyGeometryBodies : if non-empty, restrict collision checking to these bodies.
    /// \param[in] vSafetyGeometryGroups : safety geometry groups to check. if empty, GetSafetyGeometryGroups of this robot.
    /// \param[in] fMaxSpeedMult : upper bound of the result.
    /// \return the speed mult in [0, fMaxSpeedMult]. 0 if the robot collides at rest, or the prediction collides even at the lowest speed mult. fMaxSpeedMult if IsVelocityPredictedSafetySupported is false.
    /// The state of the robot is kept, since the planners call it in the middle of their checks.
    virtual dReal ComputeVelocityPredictedSafeSpeedMult(const std::vector<dReal>& vDOFPositions,
                                                        const std::vector<dReal>& vDOFVelocities,
                                                        const std::vector<int>& vDOFIndices,
                                                        const std::vector<OpenRAVE::KinBodyConstPtr>& vSafetyGeometryBodies,
                                                        const std::vector<std::string>& vSafetyGeometryGroups,
                                                        dReal fMaxSpeedMult)
    {
        return fMaxSpeedMult;
    }

    /// \brief true if this robot computes ComputeVelocityPredictedSafeSpeedMult.
    virtual bool IsVelocityPredictedSafetySupported() const
    {
        return false;
    }

protected:
    RobotBase(EnvironmentBasePtr penv);

    /// \brief Proprocess the manipulators and sensors and build the specific robot hashes.
    void _ComputeInternalInformation() override;

    void _DeinitializeInternalInformation() override;

    /// \brief Proprocess with _vecConnectedBodies and reinitialize robot.
    virtual void _ComputeConnectedBodiesInformation();

    virtual void _DeinitializeConnectedBodiesInformation();

    /// \brief Called to notify the body that certain groups of parameters have been changed.
    ///
    /// This function in calls every registers calledback that is tracking the changes.
    virtual void _PostprocessChangedParameters(uint32_t parameters) override;

    virtual void _UpdateAttachedSensors();

    /// \brief preprocess for restore for Save_GrabbedBodies.
    /// \param[out] grabbedDataByEnvironmentIndex : original data for grabbedDataByEnvironmentIndex. if connected body change is observed, invalidate the collision related cache in it.
    /// \param[in] vConnectedBodyActiveStates : connected bodies states, which is compared with this robot's connected bodies states.
    virtual void _PreprocessRestoreGrabbedBodies(std::unordered_map<int, KinBody::SavedGrabbedData>& grabbedDataByEnvironmentIndex,
                                                 const std::vector<int8_t>& vConnectedBodyActiveStates) const;

    /// \brief Restore states from other robot. Please also see KinBody::_RestoreStateForClone as well.
    /// \param[in] bRestoreGrabbedBodiesOnly : true if only restore grabbed bodies. otherwise, restore other states.
    virtual void _RestoreStateForClone(const RobotBasePtr& pOriginalRobot, const bool bRestoreGrabbedBodiesOnly);

    std::vector<ManipulatorPtr> _vecManipulators; ///< \see GetManipulators
    ManipulatorPtr _pManipActive;

    std::vector<AttachedSensorPtr> _vecAttachedSensors; ///< \see GetAttachedSensors

    std::vector<ConnectedBodyPtr> _vecConnectedBodies;  ///< \see GetConnectedBodies
    std::vector<GripperInfoPtr> _vecGripperInfos; /// \see GetGripperInfos

    std::vector<int> _vActiveDOFIndices, _vAllDOFIndices;
    Vector vActvAffineRotationAxis;
    int _nActiveDOF; ///< Active degrees of freedom; if -1, use robot dofs
    int _nAffineDOFs; ///< dofs describe what affine transformations are allowed

    Vector _vTranslationLowerLimits, _vTranslationUpperLimits, _vTranslationMaxVels, _vTranslationResolutions, _vTranslationWeights;
    /// the xyz components are used if the rotation axis is solely about X,Y,or Z; otherwise the W component is used.
    Vector _vRotationAxisLowerLimits, _vRotationAxisUpperLimits, _vRotationAxisMaxVels, _vRotationAxisResolutions, _vRotationAxisWeights;
    Vector _vRotation3DLowerLimits, _vRotation3DUpperLimits, _vRotation3DMaxVels, _vRotation3DResolutions, _vRotation3DWeights;
    Vector _vRotationQuatLimitStart;
    dReal _fQuatLimitMaxAngle, _fQuatMaxAngleVelocity, _fQuatAngleResolution, _fQuatAngleWeight;

    ConfigurationSpecification _activespec;

private:
    virtual const char* GetHash() const override {
        return OPENRAVE_ROBOT_HASH;
    }
    virtual const char* GetKinBodyHash() const {
        return OPENRAVE_KINBODY_HASH;
    }
    mutable std::string __hashrobotstructure;
    mutable std::vector<dReal> _vTempRobotJoints;

#ifdef RAVE_PRIVATE
#ifdef _MSC_VER
    friend class Environment;
    friend class OpenRAVEXMLParser::RobotXMLReader;
    friend class OpenRAVEXMLParser::ManipulatorXMLReader;
    friend class OpenRAVEXMLParser::AttachedSensorXMLReader;
    friend class XFileReader;
#else
    friend class ::Environment;
    friend class ::OpenRAVEXMLParser::RobotXMLReader;
    friend class ::OpenRAVEXMLParser::ManipulatorXMLReader;
    friend class ::OpenRAVEXMLParser::AttachedSensorXMLReader;
    friend class ::XFileReader;
#endif
#endif
    friend class ColladaWriter;
    friend class ColladaReader;
    friend class RaveDatabase;
    friend class Grabbed;
};

} // end namespace OpenRAVE

#endif   // ROBOT_H
