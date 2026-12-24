// -*- coding: utf-8 -*-
// Copyright (C) 2006-2012 Rosen Diankov <rosen.diankov@gmail.com>
//
// This program is free software: you can redistribute it and/or modify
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
#include "plugindefs.h"

#include <openrave/planningutils.h>

class GrasperPlanner :  public PlannerBase
{
    enum CollisionType
    {
        CT_AvoidLinkHit = 1,
        CT_SelfCollision = 2,
        CT_TargetCollision = 4,
        CT_EnvironmentCollision = 8,
        CT_RegularCollision = (CT_TargetCollision|CT_EnvironmentCollision),
        CT_CollisionMask = 0x000000ff,
        CT_NothingHit = 0x100,
        CT_LinkMask = 0xff000000,
        CT_LinkMaskShift = 24,
    };

public:
    GrasperPlanner(EnvironmentBasePtr penv, std::istream& sinput) : PlannerBase(penv), _report(new CollisionReport()) {
        __description = ":Interface Authors: Rosen Diankov, Dmitry Berenson\n\nSimple planner that performs a follow and squeeze operation of a robotic hand.";
    }
    PlannerStatus InitPlan(RobotBasePtr pbase, PlannerParametersConstPtr pparams) override
    {
        EnvironmentLock lock(GetEnv()->GetMutex());
        _robot = pbase;

        if( _robot->GetActiveDOF() <= 0 ) {
            std::stringstream ss;
            ss << "env=" << GetEnv()->GetNameId()
               << " robot \"" << _robot->GetName() << "\" has active dof(" << _robot->GetActiveDOF() << ") <= 0";
            return PlannerStatus(ss.str(), PS_Failed);
        }

        _parameters.reset(new GraspParameters(GetEnv()));
        _parameters->copy(pparams);

        if( _parameters->btightgrasp ) {
            RAVELOG_WARN("tight grasping not supported yet\n");
        }
        _vAvoidLinkGeometry.resize(0);
        FOREACH(itavoid,_parameters->vavoidlinkgeometry) {
            KinBody::LinkPtr plink = _robot->GetLink(*itavoid);
            if( !plink ) {
                RAVELOG_WARN(str(boost::format("failed to find avoiding link %s")%*itavoid));
                continue;
            }
            _vAvoidLinkGeometry.push_back(plink);
        }

        return PlannerStatus(PS_HasSolution);
    }

    PlannerStatus PlanPath(TrajectoryBasePtr ptraj, int planningoptions) override
    {
        if(!_parameters) {
            return PlannerStatus(PS_Failed);
        }
        EnvironmentLock lock(GetEnv()->GetMutex());
        RobotBase::RobotStateSaver saver(_robot);
        RobotBase::ManipulatorPtr pmanip = _robot->GetActiveManipulator();

        {
            // need full 6D transform or otherwise data will be lost
            // do not clear the trajectory because the user might want to append the grasp point to it
            ConfigurationSpecification spec;
            if( ptraj->GetConfigurationSpecification().GetDOF() > 0 && ptraj->GetNumWaypoints() > 0 ) {
                spec = ptraj->GetConfigurationSpecification();
            }
            else {
                spec = _robot->GetActiveConfigurationSpecification();
                if( spec.GetDOF() == 0 ) {
                    return PlannerStatus(PS_Failed);
                }
                ptraj->Init(spec);
            }
            FOREACH(itgroup,spec._vgroups) {
                if( itgroup->name.size() >= 16 && itgroup->name.substr(0,16) == "affine_transform" ) {
                    stringstream ss(itgroup->name.substr(16));
                    string robotname;
                    int affinedofs=0;
                    ss >> robotname >> affinedofs;
                    if( !!ss && robotname == _robot->GetName() && affinedofs != DOF_Transform ) {
                        stringstream snew;
                        snew << "affine_transform " << _robot->GetName() << " " << DOF_Transform;
                        itgroup->name = snew.str();
                        itgroup->dof = RaveGetAffineDOF(DOF_Transform);
                    }
                }
            }
            spec.ResetGroupOffsets();
            planningutils::ConvertTrajectorySpecification(ptraj,spec);
        }

        CollisionCheckerMngr checkermngr(GetEnv(),"");
        std::vector<CollisionCheckerBasePtr> vCollisionCheckers;
        GetEnv()->GetCollisionCheckers(vCollisionCheckers);
        for(const CollisionCheckerBasePtr& pChecker : vCollisionCheckers) {
            pChecker->SetCollisionOptions(0);
        }

        // do not disable any links of the robot here!
        KinBody::LinkPtr pbase;
        if( !!pmanip ) {
            pbase = pmanip->GetBase();
            pmanip->GetChildLinks(_vlinks);

        }
        else {
            _vlinks = _robot->GetLinks();
            pbase = _vlinks.at(0);
        }

        if( (int)_parameters->vinitialconfig.size() == _robot->GetActiveDOF() ) {
            _robot->SetActiveDOFValues(_parameters->vinitialconfig,KinBody::CLA_CheckLimitsSilent);
        }

        Transform tbase = pbase->GetTransform(), trobot = _robot->GetTransform();
        Transform ttorobot = tbase.inverse() * trobot;
        Vector vapproachdir;
        Transform tTarget, tTargetOffset;
        if( !!_parameters->targetbody ) {
            tTarget = _parameters->targetbody->GetTransform();
            if( _parameters->fgraspingnoise > 0 ) {
                dReal frotratio = RaveRandomFloat();     // ratio due to rotation
                Vector vrandtrans = _parameters->fgraspingnoise*(1-frotratio)*Vector(2.0f*RaveRandomFloat()-1.0f, 2.0f*RaveRandomFloat()-1.0f, 2.0f*RaveRandomFloat()-1.0f);
                Vector vrandaxis;
                while(1) {
                    vrandaxis = Vector(2.0f*RaveRandomFloat()-1.0f, 2.0f*RaveRandomFloat()-1.0f, 2.0f*RaveRandomFloat()-1.0f);
                    if( vrandaxis.lengthsqr3() > 0 && vrandaxis.lengthsqr3() <= 1 ) {
                        break;
                    }
                }

                // find furthest point from origin of body and rotate around center
                AABB ab;
                {
                    // have to compute in the target's coordinate system since aabb extents change
                    KinBody::KinBodyStateSaver saver756(_parameters->targetbody);
                    _parameters->targetbody->SetTransform(Transform());
                    ab = _parameters->targetbody->ComputeAABB();
                }
                dReal fmaxradius = RaveSqrt(ab.extents.lengthsqr3());
                tTargetOffset.rot = quatFromAxisAngle(vrandaxis,RaveRandomFloat()*_parameters->fgraspingnoise*frotratio*fmaxradius);
                Vector abposglobal = _parameters->targetbody->GetTransform()*ab.pos;
                tTargetOffset.trans = tTargetOffset.rotate(-abposglobal)+abposglobal+vrandtrans;
            }
        }

        vapproachdir = (tTargetOffset*tTarget).rotate(_parameters->vtargetdirection);

        std::vector<int> vordereddofindices;
        if( _parameters->vordereddofindices.size() == _robot->GetActiveDOFIndices().size() ) {
            vordereddofindices = _parameters->vordereddofindices;
        }
        else {
            vordereddofindices = _robot->GetActiveDOFIndices();
        }
        // will also need a mapping between vordereddofindices and vactivedofindices

        if( _parameters->btransformrobot ) {
            _robot->SetTransform(Transform());     // this is necessary to reset any 'randomness' introduced from the current state

            if( !!pmanip ) {
                tbase.rot = quatFromAxisAngle(_parameters->vmanipulatordirection,_parameters->ftargetroll);
                tbase.trans = Vector(0,0,0);

                // set the robot so that its palm is facing the approach direction find the closest rotation
                Transform torient; torient.rot = quatRotateDirection(_parameters->vmanipulatordirection, _parameters->vtargetdirection);
                tbase = torient * tbase;
                // make sure origin of pbase is on target position
                tbase.trans = _parameters->vtargetposition;

                // transform into base
                tbase = tbase * pmanip->GetTransform().inverse() * pbase->GetTransform();
            }
            else {
                RAVELOG_DEBUG("no active manipulator for robot, cannot get palm direction\n");
                tbase.trans = _parameters->vtargetposition;
            }

            tbase = tTargetOffset * tTarget * tbase;
            trobot = tbase*ttorobot;
            _robot->SetTransform(trobot);

            //Transform tstartmanip = pmanip->GetTransform();

            dReal step_size = 0.05f;
            //backup the robot until it is no longer colliding with the object
            if( !_parameters->targetbody ) {
                while(1) {
                    if(!GetEnv()->CheckCollision(KinBodyConstPtr(_robot))) {
                        break;
                    }
                    trobot.trans -= vapproachdir * step_size;
                    _robot->SetTransform(trobot);
                }
            }
            else {
                while(1) {
                    if(!GetEnv()->CheckCollision(KinBodyConstPtr(_robot),KinBodyConstPtr(_parameters->targetbody))) {
                        break;
                    }
                    trobot.trans -= vapproachdir * step_size;
                    _robot->SetTransform(trobot);
                }
            }
        }

        int nLinksCollideObstacle = 0;     // number of links that have collided with an obstacle

        std::vector<dReal> dofvals;
        _robot->GetActiveDOFValues(dofvals);

        if( !_parameters->targetbody ) {
            vector<KinBodyPtr> vbodies;
            GetEnv()->GetBodies(vbodies);
            Vector vmin, vmax;
            bool bInitialized = false;
            FOREACH(itbody,vbodies) {
                if( *itbody == _robot ) {
                    continue;
                }
                AABB ab = (*itbody)->ComputeAABB();
                if( !bInitialized ) {
                    vmin = ab.pos-ab.extents;
                    vmax = ab.pos+ab.extents;
                    bInitialized = true;
                    continue;
                }

                Vector vmin2 = ab.pos-ab.extents, vmax2 = ab.pos+ab.extents;
                if( vmin.x > vmin2.x ) {
                    vmin.x = vmin2.x;
                }
                if( vmin.y > vmin2.y ) {
                    vmin.y = vmin2.y;
                }
                if( vmin.z > vmin2.z ) {
                    vmin.z = vmin2.z;
                }
                if( vmax.x < vmax2.x ) {
                    vmax.x = vmax2.x;
                }
                if( vmax.y < vmax2.y ) {
                    vmax.y = vmax2.y;
                }
                if( vmax.z < vmax2.z ) {
                    vmax.z = vmax2.z;
                }
            }

            if( !bInitialized ) {
                RAVELOG_WARN("no objects in environment\n");
                _vTargetCenter = pmanip->GetTransform().trans;
                _fTargetRadius = 0;
            }
            else {
                _vTargetCenter = 0.5f * (vmin+vmax);
                _fTargetRadius = 0.5f * RaveSqrt((vmax-vmin).lengthsqr3());
            }
        }
        else {
            AABB ab = _parameters->targetbody->ComputeAABB();
            _vTargetCenter = ab.pos;
            _fTargetRadius = RaveSqrt(ab.extents.lengthsqr3());
        }

        if( _robot->GetAffineDOF() ) {
            int ct = _MoveStraight(ptraj, vapproachdir, dofvals, CT_RegularCollision);
            if( ct & CT_NothingHit ) {
                std::string description = "robot did not hit anything, planner failing...\n";
                RAVELOG_DEBUG(description);
                return PlannerStatus(description, PS_Failed);
            }

            dReal* pX = NULL, *pY = NULL, *pZ = NULL;
            if( _robot->GetAffineDOF() & DOF_X ) {
                pX = &dofvals.at(_robot->GetAffineDOFIndex(DOF_X));
            }
            if( _robot->GetAffineDOF() & DOF_Y ) {
                pY = &dofvals.at(_robot->GetAffineDOFIndex(DOF_Y));
            }
            if( _robot->GetAffineDOF() & DOF_Z ) {
                pZ = &dofvals.at(_robot->GetAffineDOFIndex(DOF_Z));
            }

            if( _parameters->fstandoff > 0 || _parameters->vintersectplane.lengthsqr4() > 0.5 ) {
                // move the robot out of collision first
                dReal fstandoff = _parameters->fstandoff;
                if( ct & CT_EnvironmentCollision ) {
                    dReal oldX=0, oldY=0, oldZ=0;
                    if( !!pX ) {
                        oldX = *pX;
                    }
                    if( !!pY ) {
                        oldY = *pY;
                    }
                    if( !!pZ ) {
                        oldZ = *pZ;
                    }
                    _MoveStraight(ptraj, vapproachdir, dofvals, CT_TargetCollision);
                    // hit the environment, so have to get the real standoff
                    dReal f = 0;
                    if( !!pX ) {
                        f += (*pX-oldX)*vapproachdir.x;
                    }
                    if( !!pY ) {
                        f += (*pY-oldY)*vapproachdir.y;
                    }
                    if( !!pZ ) {
                        f += (*pZ-oldZ)*vapproachdir.z;
                    }
                    // if robot moved more than standoff, than it means gripper is in collision with environment sooner, so have to change the standoff
                    if( fstandoff < f ) {
                        fstandoff = f;
                    }
                }
                if( _parameters->fstandoff > 0 ) {
                    Vector v = -vapproachdir*fstandoff;
                    if( pX != NULL ) {
                        *pX += v.x;
                    }
                    if( pY != NULL ) {
                        *pY += v.y;
                    }
                    if( pZ != NULL ) {
                        *pZ += v.z;
                    }
                    _robot->SetActiveDOFValues(dofvals,KinBody::CLA_CheckLimitsSilent);
                    if( (!_parameters->targetbody && GetEnv()->CheckCollision(KinBodyConstPtr(_robot))) || (!!_parameters->targetbody && GetEnv()->CheckCollision(KinBodyConstPtr(_robot),KinBodyConstPtr(_parameters->targetbody))) ) {
                        RAVELOG_DEBUG("grasp in collision from standoff, moving back\n");
                        if( pX != NULL ) {
                            *pX -= v.x;
                        }
                        if( pY != NULL ) {
                            *pY -= v.y;
                        }
                        if( pZ != NULL ) {
                            *pZ -= v.z;
                        }
                        _robot->SetActiveDOFValues(dofvals,KinBody::CLA_CheckLimitsSilent);
                    }
                    // check that anything that should be avoided is not hit
                    ct = 0;
                    for(int q = 0; q < (int)_vlinks.size(); q++) {
                        ct = _CheckCollision(KinBody::LinkConstPtr(_vlinks[q]), KinBodyPtr());
                        if( ct&CT_AvoidLinkHit ) {
                            break;
                        }
                    }
                }
                else if( _parameters->vintersectplane.lengthsqr4() > 0.5 ) {
                    Vector vcurrenttrans = pmanip->GetTransform().trans;
                    dReal fapproachnorm = vapproachdir.dot3(_parameters->vintersectplane);
                    if( RaveFabs(fapproachnorm) > 0.0001 ) {
                        dReal fapproach = (-_parameters->vintersectplane.w - vcurrenttrans.dot3(_parameters->vintersectplane))/fapproachnorm;
                        Vector vdeltatrans = vapproachdir*fapproach;
                        if( pX != NULL ) {
                            *pX += vdeltatrans.x;
                        }
                        if( pY != NULL ) {
                            *pY += vdeltatrans.y;
                        }
                        if( pZ != NULL ) {
                            *pZ += vdeltatrans.z;
                        }
                        _robot->SetActiveDOFValues(dofvals,KinBody::CLA_CheckLimitsSilent);
                        // check that anything that should be avoided is not hit
                        ct = 0;
                        for(int q = 0; q < (int)_vlinks.size(); q++) {
                            ct = _CheckCollision(KinBody::LinkConstPtr(_vlinks[q]), KinBodyPtr());
                            if( ct&CT_AvoidLinkHit ) {
                                break;
                            }
                        }
                    }
                }
            }

            // check that anything that should be avoided is not hit
            if( ct&CT_AvoidLinkHit ) {
                string targetname = !_parameters->targetbody ? string() : _parameters->targetbody->GetName();
                std::string description = str(boost::format("hit link that needed to be avoided: %s, target=%s\n")%_report->__str__()%targetname);
                RAVELOG_VERBOSE(description);
                return PlannerStatus(description, PS_Failed, _report);
            }
        }

        std::vector<dReal> vlowerlim, vupperlim;
        _robot->GetActiveDOFLimits(vlowerlim,vupperlim);
        vector<dReal> vchuckingdir(_robot->GetActiveDOF(),0);
        if( (int)_parameters->vgoalconfig.size() == _robot->GetActiveDOF() ) {
            vchuckingdir = _parameters->vgoalconfig;
        }
        else {
            // get chucking direction from manipulators
            for(size_t i = 0; i < _robot->GetActiveDOFIndices().size(); ++i) {
                FOREACHC(itmanip, _robot->GetManipulators()) {
                    BOOST_ASSERT((*itmanip)->GetChuckingDirection().size() == (*itmanip)->GetGripperIndices().size());
                    vector<int>::const_iterator itchucking = (*itmanip)->GetChuckingDirection().begin();
                    FOREACHC(itgripper,(*itmanip)->GetGripperIndices()) {
                        if(( *itchucking != 0) &&( *itgripper == _robot->GetActiveDOFIndices().at(i)) ) {
                            vchuckingdir.at(i) = *itchucking;
                            break;
                        }
                        itchucking++;
                    }
                }
            }
        }

        //close the fingers one by one
        for(size_t ifing = 0; ifing < vordereddofindices.size(); ifing++) {
            std::vector<int>::const_iterator itindex = std::find(_robot->GetActiveDOFIndices().begin(), _robot->GetActiveDOFIndices().end(), vordereddofindices[ifing]);
            BOOST_ASSERT(itindex != _robot->GetActiveDOFIndices().end());
            int iindex = itindex - _robot->GetActiveDOFIndices().begin();
            // Now we have that vordereddofindices[ifing] = vactivedofindices[iindex]; So can access upperlim, lowerlim, etc. with iindex

            if( vchuckingdir.at(iindex) == 0 ) {
                // not a real joint, so skip
                continue;
            }
            // int nDOFIndex = _robot->GetActiveDOFIndices().at(ifing);
            int nDOFIndex = vordereddofindices.at(ifing);
            dReal fmult = 1;
            KinBody::JointPtr pjoint = _robot->GetJointFromDOFIndex(nDOFIndex);
            if( pjoint->IsPrismatic(nDOFIndex-pjoint->GetDOFIndex()) ) {
                fmult = _parameters->ftranslationstepmult;
            }
            dReal step_size = _parameters->fcoarsestep*fmult;

            bool collision = false;
            bool coarse_pass = true;     ///this parameter controls the coarseness of the step
            int num_iters = (int)((vupperlim[iindex] - vlowerlim[iindex])/step_size+0.5)+1;
            if( num_iters <= 1 ) {
                num_iters = 2; // need at least 2 iterations because of coarse/fine step tuning
            }
            _robot->SetActiveDOFValues(dofvals,KinBody::CLA_CheckLimitsSilent);
            _robot->GetActiveDOFValues(dofvals);
            int ct = _CheckCollision(KinBody::JointConstPtr(pjoint),KinBodyPtr());
            if( ct&CT_CollisionMask ) {
                RAVELOG_DEBUG(str(boost::format("gripper initially in collision: %s\n")%_report->__str__()));
                if( _parameters->bavoidcontact ) {
                    string targetname = !_parameters->targetbody ? string() : _parameters->targetbody->GetName();
                    std::string description = str(boost::format("gripper in collision without moving and bavoidcontact==True. target=%s, contact=%s\n")%targetname%_report->__str__());
                    RAVELOG_WARN(description);
                    return PlannerStatus(description, PS_Failed, _report);
                }
                continue;
            }

            while(num_iters-- > 0) {
                // set manip joints that haven't been covered so far
                if( (vchuckingdir[iindex] > 0 && dofvals[iindex] > vupperlim[iindex]+step_size ) || ( vchuckingdir[iindex] < 0 && dofvals[iindex] < vlowerlim[iindex]-step_size ) ) {
                    break;
                }

                dofvals[iindex] += vchuckingdir[iindex] * step_size;
                _robot->SetActiveDOFValues(dofvals,KinBody::CLA_CheckLimitsSilent);
                _robot->GetActiveDOFValues(dofvals);
                ct = _CheckCollision(KinBody::JointConstPtr(pjoint),KinBodyPtr());
                if( ct&CT_CollisionMask ) {
                    if(coarse_pass) {
                        //coarse step collided, back up and shrink step
                        coarse_pass = false;
                        // move back one step before switching to smaller step size
                        dofvals[iindex] -= vchuckingdir[iindex] * step_size;
                        num_iters = (int)(step_size/(_parameters->ffinestep*fmult))+1;
                        step_size = _parameters->ffinestep*fmult;
                        continue;
                    }
                    else {
                        if( ct & CT_AvoidLinkHit ) {
                            std::string description = str(boost::format("hit link that needed to be avoided: %s\n")%_report->__str__());
                            RAVELOG_VERBOSE(description);
                            return PlannerStatus(description, PS_Failed, _report);
                        }

                        int linkindex = (ct&CT_LinkMask)>>CT_LinkMaskShift;
                        KinBody::LinkPtr plink = _robot->GetLinks().at(linkindex);
                        if( IS_DEBUGLEVEL(Level_Verbose) ) {
                            RAVELOG_VERBOSE(str(boost::format("Collision (0x%x) of link %s using joint %s(%d), value=%f [%s]\n")%ct%plink->GetName()%pjoint->GetName()%nDOFIndex%dofvals[iindex]%_report->__str__()));
                            stringstream ss; ss << "Transform: " << plink->GetTransform() << "Joint Vals: ";
                            for(int vi = 0; vi < _robot->GetActiveDOF(); vi++) {
                                ss << dofvals[vi] << " ";
                            }
                            ss << endl;
                            RAVELOG_VERBOSE(ss.str());
                        }

                        if( (ct & CT_SelfCollision) || _parameters->bavoidcontact ) {
                            dofvals[iindex] -= vchuckingdir[iindex] * step_size;
                            break;
                        }
                        nLinksCollideObstacle++;
                        collision = true;
                    }
                }

                if(_parameters->breturntrajectory) {
                    ptraj->Insert(ptraj->GetNumWaypoints(),dofvals,_robot->GetActiveConfigurationSpecification());
                }
                if(collision) {
                    break;
                }
            }
        }

        bool bAddLastPoint = true;
        _robot->SetActiveDOFValues(dofvals,KinBody::CLA_CheckLimitsSilent);
        _robot->GetActiveDOFValues(dofvals);
        for(int q = 0; q < (int)_vlinks.size(); q++) {
            int ct = _CheckCollision(KinBody::LinkConstPtr(_vlinks[q]), KinBodyPtr());
            if( ct & CT_AvoidLinkHit ) {
                std::string description = "grasp planner hit link that needed to be avoided\n";
                RAVELOG_VERBOSE(description);
                return PlannerStatus(description, PS_Failed);
            }
            if( ct & CT_SelfCollision ) {
                RAVELOG_VERBOSE("grasp planner ignoring last point\n");
                bAddLastPoint = false;
            }
        }

        if( bAddLastPoint && !_parameters->breturntrajectory ) {
            // don't forget the final point!, it is most likely in collision
            _robot->GetActiveDOFValues(dofvals);
            ptraj->Insert(ptraj->GetNumWaypoints(),dofvals,_robot->GetActiveConfigurationSpecification());
        }

        RAVELOG_VERBOSE("grasp planner finishing\n");
        return ptraj->GetNumWaypoints() > 0 ? PlannerStatus(PS_HasSolution) : PlannerStatus(PS_Failed);     // only return true if there is at least one valid pose!
    }

    virtual int _CheckCollision(KinBody::JointConstPtr pjoint, KinBodyPtr targetbody)
    {
        int ct = 0;
        for(int q = 0; q < (int)_vlinks.size(); q++) {
            if(_robot->DoesAffect(pjoint->GetJointIndex(),_vlinks[q]->GetIndex())  && ((ct = _CheckCollision(KinBody::LinkConstPtr(_vlinks[q]), targetbody)) & CT_CollisionMask) ) {
                break;
            }
        }
        return ct;
    }

    virtual int _CheckCollision(KinBody::LinkConstPtr plink, KinBodyPtr targetbody)
    {
        int ct = (plink->GetIndex()<<CT_LinkMaskShift);
        bool bcollision;
        if( !!targetbody ) {
            bcollision = GetEnv()->CheckCollision(plink, KinBodyConstPtr(targetbody),_report);
        }
        else {
            bcollision = GetEnv()->CheckCollision(plink,_report);
        }
        if( bcollision ) {
            for(int icollision = 0; icollision < _report->nNumValidCollisions; ++icollision ) {
                const CollisionPairInfo& cpinfo = _report->vCollisionInfos[icollision];

                bool bTargetCollision1 = false, bTargetCollision2 = false;
                if( !!_parameters->targetbody ) {
                    const std::string& targetname = _parameters->targetbody->GetName();
                    bTargetCollision1 = cpinfo.CompareFirstBodyName(targetname) == 0;
                    bTargetCollision2 = cpinfo.CompareSecondBodyName(targetname) == 0;
                }
                if( bTargetCollision1 || bTargetCollision2 ) {
                    ct |= CT_TargetCollision;
                }
                else {
                    ct |= CT_EnvironmentCollision;
                }

                if( cpinfo.CompareFirstBodyName(_robot->GetName()) == 0 ) {
                    for(KinBody::LinkPtr& pavoidlink : _vAvoidLinkGeometry) {
                        if( cpinfo.CompareFirstLinkName(pavoidlink->GetName()) == 0 ) {
                            ct |= CT_AvoidLinkHit;
                            break;
                        }
                    }
                }
                if( cpinfo.CompareSecondBodyName(_robot->GetName()) == 0 ) {
                    for(KinBody::LinkPtr& pavoidlink : _vAvoidLinkGeometry) {
                        if( cpinfo.CompareSecondLinkName(pavoidlink->GetName()) == 0 ) {
                            ct |= CT_AvoidLinkHit;
                            break;
                        }
                    }
                }

                if( _parameters->bonlycontacttarget ) {
                    // check if hit anything besides the target
                    if( (cpinfo.CompareFirstBodyName(plink->GetParent()->GetName()) != 0 && !bTargetCollision1) || (cpinfo.CompareSecondBodyName(plink->GetParent()->GetName()) != 0 && !bTargetCollision2) ) {
                        ct |= CT_AvoidLinkHit;
                    }
                }
            }

            return ct;
        }

        if(_robot->CheckSelfCollision(_report)) {
            ct |= CT_SelfCollision;
        }
        return ct;
    }

    virtual RobotBasePtr GetRobot() {
        return _robot;
    }
    virtual PlannerParametersConstPtr GetParameters() const {
        return _parameters;
    }

protected:
    virtual int _MoveStraight(TrajectoryBasePtr ptraj, const Vector& vapproachdir, vector<dReal>& dofvals, int checkcollisions)
    {
        dReal* pX = NULL, *pY = NULL, *pZ = NULL;
        if( _robot->GetAffineDOF() & DOF_X ) {
            pX = &dofvals.at(_robot->GetAffineDOFIndex(DOF_X));
        }
        if( _robot->GetAffineDOF() & DOF_Y ) {
            pY = &dofvals.at(_robot->GetAffineDOFIndex(DOF_Y));
        }
        if( _robot->GetAffineDOF() & DOF_Z ) {
            pZ = &dofvals.at(_robot->GetAffineDOFIndex(DOF_Z));
        }

        KinBodyPtr targetbody;
        if( !(checkcollisions & CT_EnvironmentCollision) && (checkcollisions&CT_TargetCollision) ) {
            targetbody = _parameters->targetbody;
        }

        bool bMoved = false;
        Vector v = vapproachdir * (_parameters->fcoarsestep*_parameters->ftranslationstepmult);
        int ct = 0;
        while(1) {
            ct = 0;
            for(int q = 0; q < (int)_vlinks.size(); q++) {
                ct = _CheckCollision(KinBody::LinkConstPtr(_vlinks[q]), targetbody);
                if( ct&checkcollisions ) {
                    break;
                }
            }
            if( ct&checkcollisions ) {
                break;
            }

            if(_parameters->breturntrajectory) {
                ptraj->Insert(ptraj->GetNumWaypoints(),dofvals, _robot->GetActiveConfigurationSpecification());
            }

            if( pX != NULL ) {
                *pX += v.x;
            }
            if( pY != NULL ) {
                *pY += v.y;
            }
            if( pZ != NULL ) {
                *pZ += v.z;
            }
            _robot->SetActiveDOFValues(dofvals,KinBody::CLA_CheckLimitsSilent);
            bMoved = true;

            // check if robot is already past all objects
            AABB abRobot = _robot->ComputeAABB();
            if( vapproachdir.dot(abRobot.pos-_vTargetCenter) > _fTargetRadius + RaveSqrt(abRobot.extents.lengthsqr3()) ) {
                return CT_NothingHit;
            }
        }

        if( !bMoved ) {
            return ct;
        }

        // move back and try again with a finer step
        if( pX != NULL ) {
            *pX -= v.x;
        }
        if( pY != NULL ) {
            *pY -= v.y;
        }
        if( pZ != NULL ) {
            *pZ -= v.z;
        }
        // know the robot is not in collision at this point
        v = vapproachdir * (_parameters->ffinestep*_parameters->ftranslationstepmult);
        while(1) {
            if( pX != NULL ) {
                *pX += v.x;
            }
            if( pY != NULL ) {
                *pY += v.y;
            }
            if( pZ != NULL ) {
                *pZ += v.z;
            }
            _robot->SetActiveDOFValues(dofvals,KinBody::CLA_CheckLimitsSilent);

            if(_parameters->breturntrajectory) {
                ptraj->Insert(ptraj->GetNumWaypoints(),dofvals, _robot->GetActiveConfigurationSpecification());
            }

            ct = 0;
            for(int q = 0; q < (int)_vlinks.size(); q++) {
                ct = _CheckCollision(KinBody::LinkConstPtr(_vlinks[q]), targetbody);
                if( ct&checkcollisions ) {
                    break;
                }
            }
            if( ct&checkcollisions ) {
                break;
            }
        }

        return ct;
    }
    CollisionReportPtr _report;
    boost::shared_ptr<GraspParameters> _parameters;
    RobotBasePtr _robot;
    vector<KinBody::LinkPtr> _vAvoidLinkGeometry;
    std::vector<KinBody::LinkPtr> _vlinks;
    Vector _vTargetCenter;
    dReal _fTargetRadius;
};

PlannerBasePtr CreateGrasperPlanner(EnvironmentBasePtr penv, std::istream& sinput)
{
    return PlannerBasePtr(new GrasperPlanner(penv,sinput));
}
