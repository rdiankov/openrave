#include "fclmanagercache.h"

namespace fclrave {

FCLCollisionManagerInstance::KinBodyCache::KinBodyCache()
    : nLastStamp(0)
    , nLinkUpdateStamp(0)
    , nGeometryUpdateStamp(0)
    , nAttachedBodiesUpdateStamp(0)
    , nActiveDOFUpdateStamp(0) {}

FCLCollisionManagerInstance::KinBodyCache::KinBodyCache(const KinBodyConstPtr& pbody, const FCLSpace::FCLKinBodyInfoPtr& pinfo) {
    std::vector<uint64_t> linkEnableStateCacheDummy;
    SetBodyData(pbody, pinfo, linkEnableStateCacheDummy);
}

void FCLCollisionManagerInstance::KinBodyCache::SetBodyData(
    const KinBodyConstPtr& pbody,
    const FCLSpace::FCLKinBodyInfoPtr& pinfo,
    const std::vector<uint64_t>& linkEnableStateCache) {
    pwbody = pbody;
    pwinfo = pinfo;
    nLastStamp = pinfo->nLastStamp;
    nLinkUpdateStamp = pinfo->nLinkUpdateStamp;
    nGeometryUpdateStamp = pinfo->nGeometryUpdateStamp;

    geometrygroup = pinfo->_geometrygroup;
    nAttachedBodiesUpdateStamp = pinfo->nAttachedBodiesUpdateStamp;
    nActiveDOFUpdateStamp = pinfo->nActiveDOFUpdateStamp;
    if (linkEnableStateCache.empty()) {
        linkEnableStatesBitmasks = pbody->GetLinkEnableStatesMasks();
    } else {
        linkEnableStatesBitmasks = linkEnableStateCache;
    }
}

void FCLCollisionManagerInstance::KinBodyCache::Invalidate(bool warnOnNonEmptyColObjs) {
    if (!IsValid()) {
        // RAVELOG_INFO_FORMAT("0x%x is previously invalidated, or was never valid.", this);
        return;
    }
    if (!vcolobjs.empty() && warnOnNonEmptyColObjs) { // should never happen
        std::stringstream ss;
        KinBodyConstPtr pbody = pwbody.lock();
        std::string bodyName("unknown_body");
        std::string envNameId("unknown_env");
        if (!!pbody) {
            bodyName = pbody->GetName();
            envNameId = pbody->GetEnv()->GetNameId();
        }
        std::string unknown_geomgroup("unknown_geomgroup");
        const FCLSpace::FCLKinBodyInfoPtr pinfo = pwinfo.lock();
        if (!!pinfo) {
            unknown_geomgroup = pinfo->_geometrygroup;
        }
        ss << "env=" << envNameId << ", "
           << "body=" << bodyName << ", "
           << "geomgroup=\"" << unknown_geomgroup << "\", "
           << "FCLCollisionManagerInstance 0x" << hex << this << " has " << dec << vcolobjs.size() << " collision objects (";
        for (const CollisionObjectPtr& obj : vcolobjs) {
            ss << "0x" << hex << obj << ", ";
            if (!!obj) {
                const fcl::Quaternion3f& q = obj->getQuatRotation();
                const fcl::Vec3f& t = obj->getTranslation();
                const fcl::AABB& aabb = obj->getAABB();
                ss << "pose=[" << q[0] << "," << q[1] << "," << q[2] << "," << q[3] << "," << t[0] << "," << t[1] << "," << t[2] << "]; "
                   << "aabb_min=[" << aabb.min_[0] << "," << aabb.min_[1] << "," << aabb.min_[2] << "]; "
                   << "aabb_max=[" << aabb.max_[0] << "," << aabb.max_[1] << "," << aabb.max_[2] << "]; ";
            }
        }
        ss << "), but leaving untouched.";
        RAVELOG_WARN_FORMAT("%s", ss.str());
    }

    pwbody.reset();
    pwinfo.reset();
    nLastStamp = 0;
    nLinkUpdateStamp = 0;
    nGeometryUpdateStamp = 0;
    nAttachedBodiesUpdateStamp = 0;
    nActiveDOFUpdateStamp = 0;
    linkEnableStatesBitmasks.clear();
    // vcolobjs is left as is without clearing on purpose
    // clearing should happen together with manager unregisterObject
    // vcolobjs.clear();

    geometrygroup.clear();
}

FCLCollisionManagerInstance::FCLCollisionManagerInstance(FCLSpace& fclspace, BroadPhaseCollisionManagerPtr pmanager_)
    : _fclspace(fclspace)
    , pmanager(pmanager_)
    , _bTrackActiveDOF(false) {
    _lastSyncTimeStamp = OpenRAVE::utils::GetMilliTime();
}

FCLCollisionManagerInstance::~FCLCollisionManagerInstance() {
    if (_tmpSortedBuffer.size() > 0) {
        RAVELOG_INFO_FORMAT(
            "env=%s 0x%x: _tmpSortedBuffer has left over objects %d, maybe EnsureBodies was never called",
            _fclspace.GetEnvironmentId() % this % _tmpSortedBuffer.size());
    }
    _tmpSortedBuffer.resize(0);

    pmanager->clear();
    // should clear all vcolobjs notifying the destructor that manager has the objects unregistered
    for (KinBodyCache& cache : _vecCachedBodies) {
        cache.vcolobjs.clear();
    }
    if (_vecCachedBodies.size() > 10000) { // don't know good threshold
        RAVELOG_WARN_FORMAT(
            "env=%d, 0x%x: vecCachedBodies size=%d, and is probably too large. This should not grow more than maximum number of bodies simultaneously present "
            "in env. Maybe there is a bug.",
            _fclspace.GetEnvironmentId() % this % _vecCachedBodies.size());
    }
    _vecCachedBodies.clear();
}

void FCLCollisionManagerInstance::InitBodyManager(KinBodyConstPtr pbody, bool bTrackActiveDOF) {
    _ptrackingbody = pbody;
    _bTrackActiveDOF = false;
    if (bTrackActiveDOF && pbody->IsRobot()) {
        RobotBaseConstPtr probot = OpenRAVE::RaveInterfaceConstCast<RobotBase>(pbody);
        if (!!probot) {
            _UpdateActiveLinks(*probot);
            _bTrackActiveDOF = true;
        }
    }
    // RAVELOG_VERBOSE_FORMAT("env=%d, %x init with body %s, activedof=%d, att=%d",
    // pbody->GetEnv()->GetId()%this%pbody->GetName()%(int)bTrackActiveDOF%attachedBodies.size());

    pmanager->clear();
    _tmpSortedBuffer.resize(0);
    // should clear all vcolobjs notifying the destructor that manager has the objects unregistered
    for (KinBodyCache& cache : _vecCachedBodies) {
        cache.vcolobjs.resize(0);
    }
    std::vector<CollisionObjectPtr> vcolobjs;
    for (KinBodyCache& bodyCache : _vecCachedBodies) {
        bodyCache.Invalidate();
    }
    _ResetChangeCursors();
    _bIsMissingTrackingBodyLogged = false;
    const EnvironmentBase& env = *pbody->GetEnv();
    int maxBodyIndex = env.GetMaxEnvironmentBodyIndex();
    EnsureVectorSize(_vecCachedBodies, maxBodyIndex + 1);

    std::vector<KinBodyPtr> vecAttachedBodies;
    std::vector<int> vecAttachedEnvBodyIndices;
    pbody->GetAttachedEnvironmentBodyIndices(vecAttachedEnvBodyIndices);
    env.GetBodiesFromEnvironmentBodyIndices(vecAttachedEnvBodyIndices, vecAttachedBodies);

    std::vector<KinBodyPtr>::const_iterator itrAttached = vecAttachedBodies.begin();
    for (int envBodyIndex : vecAttachedEnvBodyIndices) {
        const KinBodyPtr& pAttachedBody = *itrAttached++;
        const KinBody& attachedBody = *pAttachedBody;
        const FCLSpace::FCLKinBodyInfoPtr& pinfo = _fclspace.GetInfo(attachedBody);
        if (!pinfo) {
            // don't init something that isn't initialized in this checker. Synchronize adds it once the space marks it
            _vecSkippedAttachedBodyIndices.push_back(envBodyIndex);
            RAVELOG_VERBOSE_FORMAT(
                "body %s has attached body %s which is not initialized in this checker, ignoring for now", pbody->GetName() % attachedBody.GetName());
            continue;
        }

        bool bsetUpdateStamp = false;
        _linkEnableStatesBitmasks = attachedBody.GetLinkEnableStatesMasks();
        vcolobjs.clear(); // reset any existing collision objects
        vcolobjs.resize(attachedBody.GetLinks().size(), CollisionObjectPtr());
        for (const KinBody::LinkPtr& plink : attachedBody.GetLinks()) {
            const KinBody::Link& link = *plink;
            const int linkIndex = link.GetIndex();
            if (OpenRAVE::IsLinkStateBitEnabled(_linkEnableStatesBitmasks, linkIndex)) {
                if (pAttachedBody != pbody || !_bTrackActiveDOF || _vTrackingActiveLinks.at(linkIndex)) {
                    CollisionObjectPtr pcol = _fclspace.GetLinkBV(*pinfo, linkIndex);
                    vcolobjs[linkIndex] = pcol;
                    if (!!pcol) {
                        fcl::CollisionObject* pcolObj = pcol.get();
                        CollisionGroup::const_iterator it = std::lower_bound(_tmpSortedBuffer.begin(), _tmpSortedBuffer.end(), pcolObj);
                        // keep _tmpSortedBuffer sorted so that we can efficiently search
                        if (it == _tmpSortedBuffer.end() || *it != pcolObj) {
                            _tmpSortedBuffer.insert(it, pcolObj);
                        } else {
                            RAVELOG_WARN_FORMAT(
                                "env=%s body %s link %s is added multiple times", pbody->GetEnv()->GetNameId() % pbody->GetName() % link.GetName());
                        }
                    }
                    bsetUpdateStamp = true;
                } else {
                    OpenRAVE::DisableLinkStateBit(_linkEnableStatesBitmasks, linkIndex);
                }
            }
        }

        // regardless if the linkmask, have to always add to cache in order to track!
        if (1) { // bsetUpdateStamp ) {
            // RAVELOG_VERBOSE_FORMAT("env=%d, %x adding body %s (%d) linkmask=0x%x, _tmpSortedBuffer.size()=%d",
            // attachedBody.GetEnv()->GetId()%this%attachedBody.GetName()%pbody->GetEnvironmentBodyIndex()%_GetLinkMask(_linkEnableStatesBitmasks)%_tmpSortedBuffer.size());
            // EnsureVectorSize(_vecCachedBodies, bodyIndex);
            KinBodyCache& cache = _vecCachedBodies.at(envBodyIndex);
            cache.SetBodyData(pAttachedBody, pinfo, _linkEnableStatesBitmasks);
            cache.vcolobjs.swap(vcolobjs);
        } else {
            // if( IS_DEBUGLEVEL(OpenRAVE::Level_Verbose) ) {
            //     std::stringstream ss;
            //     for(size_t ilink = 0; ilink < attachedBody.GetLinks().size(); ++ilink) {
            //         ss << (int)attachedBody.GetLinks()[ilink]->IsEnabled();
            //         if( pbody == pAttachedBody ) {
            //             ss << "(" << _vTrackingActiveLinks.at(ilink) << ")";
            //         }
            //         ss << ",";
            //     }
            //     RAVELOG_VERBOSE_FORMAT("env=%d, %x not tracking adding body %s: links=[%s]",
            //     attachedBody.GetEnv()->GetId()%this%attachedBody.GetName()%ss.str());
            // }
        }
    }
    if (_tmpSortedBuffer.size() > 0) {
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
        SaveCollisionObjectDebugInfos();
#endif
        pmanager->registerObjects(_tmpSortedBuffer); // bulk update
    }
    pmanager->setup();
}

void FCLCollisionManagerInstance::InitEnvironment(const std::vector<int8_t>& excludedEnvBodyIndices) {
    _ptrackingbody.reset();
    pmanager->clear();
    for (KinBodyCache& bodyCache : _vecCachedBodies) {
        bodyCache.Invalidate();
    }
    _ResetChangeCursors();

    _vecExcludeBodyIndices = excludedEnvBodyIndices;
    pmanager->setup();
}

void FCLCollisionManagerInstance::EnsureBodies(const std::vector<KinBodyConstPtr>& vbodies)
{
    // If there are no bodies to ensure, short-circuit.
    if (vbodies.empty()) {
        return;
    }
    const uint64_t currentSpaceRevision = _fclspace.GetCurrentRevision();
    if (currentSpaceRevision == _nLastEnsureBodiesRevision) {
        return; // nothing was marked since the last call
    }

    // Clear our scratch buffer
    _tmpSortedBuffer.resize(0);

    // Visit only the bodies marked since this function last ran: every path that fills an info marks it.
    // vbodies is FCLSpace::GetEnvBodies(), indexed by environment body index. The cursor is separate from
    // _nLastSyncRevision because Synchronize runs right after this on the same marks.
    const std::vector<uint64_t>& vecBodyRevisions = _fclspace.GetBodyRevisions();
    const int numBodyIndices = (int)std::min(vbodies.size(), vecBodyRevisions.size());

    // resize for direct lookup by body index. vbodies covers every index this loop can touch
    EnsureVectorSize(_vecCachedBodies, vbodies.size());
    FilledBodyCachesInvalidator filledBodyCachesInvalidator(*this);

    // For each changed body, ensure that we have all necessary collision info
    for (int bodyIndex = 1; bodyIndex < numBodyIndices; ++bodyIndex) {
        if (vecBodyRevisions[bodyIndex] <= _nLastEnsureBodiesRevision) {
            continue;
        }
        const KinBodyConstPtr& pbody = vbodies[bodyIndex];
        // Null bodies can be ignored
        if (!pbody) {
            continue;
        }
        const KinBody& body = *pbody;

        // If this body index is excluded, skip it.
        if (bodyIndex < (int)_vecExcludeBodyIndices.size() && _vecExcludeBodyIndices[bodyIndex]) {
            continue;
        }

        // If our cache of this body is still valid, then we don't need to recompute.
        KinBodyCache& existingCache = _vecCachedBodies.at(bodyIndex);
        if (existingCache.IsValid() && !existingCache.pwbody.owner_before(pbody) && !pbody.owner_before(existingCache.pwbody)) {
            // already cached; Synchronize picks up whatever changed on it
            continue;
        }
        if (!existingCache.vcolobjs.empty()) {
            // the index was reused by a new body. The previous one may already be gone (a checker that is not the
            // environment's gets no RemoveKinBody), but its objects are still in pmanager and must leave before the overwrite
            _UnregisterCachedCollisionObjects(existingCache);
        }

        // Calculate the collision objects for this body.
        // Note that if there are no collision volumes for an entity, _AddBody will return false.
        // We still want to cache the _absence_ of collision data however, to avoid expensive recomputes on non-colliding bodies, so cache the returned data even if it's empty.
        const FCLSpace::FCLKinBodyInfoPtr& pinfo = _fclspace.GetInfo(body);
        if (!pinfo) {
            // not initialized in this checker, and _AddBody and SetBodyData would both dereference it.
            // consuming the mark is fine: every path that later fills the info records a new one
            RAVELOG_VERBOSE_FORMAT(
                "env=%s, body %s is not initialized in this checker, ignoring for now", body.GetEnv()->GetNameId() % body.GetName());
            continue;
        }
        _AddBody(body, pinfo, _ensureBodiesCollisionObjectsCache, _linkEnableStatesBitmasks, false);
        existingCache.SetBodyData(pbody, pinfo, _linkEnableStatesBitmasks);
        existingCache.vcolobjs.swap(_ensureBodiesCollisionObjectsCache);
        _vecFilledBodyIndicesCache.push_back(bodyIndex);
    }

    if (_tmpSortedBuffer.size() > 0) {
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
        SaveCollisionObjectDebugInfos();
#endif
        pmanager->registerObjects(_tmpSortedBuffer); // bulk update
    }
    filledBodyCachesInvalidator.Disarm();

    // Clear our cached collision body vector to ensure we don't prolong the lifetime of any collision objects
    _ensureBodiesCollisionObjectsCache.clear();

    // advance only after the loop and the bulk register, so a throw leaves the marks for the next call
    _nLastEnsureBodiesRevision = currentSpaceRevision;
}

bool FCLCollisionManagerInstance::RemoveBody(const KinBody& body) {
    RAVELOG_VERBOSE_FORMAT("%u removing body %s", _lastSyncTimeStamp % body.GetName());

    const int bodyIndex = body.GetEnvironmentBodyIndex();
    if ((int)_vecCachedBodies.size() > bodyIndex && bodyIndex > 0) {
        KinBodyCache& cache = _vecCachedBodies.at(bodyIndex);
        if (cache.IsValid()) {
            _UnregisterCachedCollisionObjects(cache);

            return true;
        } else {
            RAVELOG_VERBOSE_FORMAT(
                "env=%s 0x%x body %s(envBodyIndex=%d) is invalidated in cache, maybe previously removed or never added",
                body.GetEnv()->GetNameId() % this % body.GetName() % bodyIndex);
        }
    } else {
        RAVELOG_VERBOSE_FORMAT(
            "env=%s body %s has invalid envBodyIndex=%d, cache size is %d", body.GetEnv()->GetNameId() % body.GetName() % bodyIndex % _vecCachedBodies.size());
    }
    return false;
}

/// \brief Synchronizes the element of the manager instance whose update stamps are outdated
void FCLCollisionManagerInstance::Synchronize() {
    _tmpSortedBuffer.resize(0);
    _lastSyncTimeStamp = OpenRAVE::utils::GetMilliTime();
    bool bcallsetup = false;
    bool bAttachedBodiesChanged = false;
    KinBodyConstPtr ptrackingbody = _ptrackingbody.lock();
    if (!!ptrackingbody && _bTrackActiveDOF) {
        const KinBody& trackingbody = *ptrackingbody;
        EnsureVectorSize(_vecCachedBodies, trackingbody.GetEnv()->GetMaxEnvironmentBodyIndex() + 1);

        const int trackingBodyIndex = trackingbody.GetEnvironmentBodyIndex();
        KinBodyCache& trackingCache = _vecCachedBodies.at(trackingBodyIndex);
        bool isValid = trackingCache.IsValid();
        if (!isValid && !_bIsMissingTrackingBodyLogged) {
            // logged once until the tracking body is cached again, since it stays missing while the space has no info for it
            _bIsMissingTrackingBodyLogged = true;
            std::string ssinfo;
            for (int bodyIndexCached = 0; bodyIndexCached < (int)_vecCachedBodies.size(); ++bodyIndexCached) {
                const KinBodyCache& cache = _vecCachedBodies[bodyIndexCached];
                if (cache.IsValid()) {
                    ssinfo += str(boost::format("(id=%d, linkmask="));
                    for (uint64_t bitmask : cache.linkEnableStatesBitmasks) {
                        ssinfo += str(boost::format("(0x%x:") % bitmask);
                    }
                    ssinfo += str(boost::format("(, numcols=%d") % cache.vcolobjs.size());

                    KinBodyConstPtr pbody = cache.pwbody.lock(); ///< weak pointer to body
                    if (!!pbody) {
                        ssinfo += str(boost::format("(, name=%s), ") % pbody->GetName());
                    }
                }
            }
            RAVELOG_WARN_FORMAT(
                "%x tracking body not in current cached bodies (valid=%d) (tracking body %s (id=%d)) (env %d). Current cache is: %s",
                this % isValid % trackingbody.GetName() % trackingBodyIndex % trackingbody.GetEnv()->GetId() % ssinfo);
        } else if (isValid) {
            _bIsMissingTrackingBodyLogged = false;
            FCLSpace::FCLKinBodyInfoPtr pinfo = trackingCache.pwinfo.lock();
            const FCLSpace::FCLKinBodyInfoPtr& pnewinfo = _fclspace.GetInfo(trackingbody); // necessary in case pinfos were swapped!
            // a null pnewinfo means the space dropped the body's info (a geometry reload that threw); the loop
            // below drops the cache entry
            // Also refresh when the tracked FCLKinBodyInfo object itself was swapped (e.g. a geometry-group
            // switch via SetBodyGeometryGroup): each per-group info has an independent nActiveDOFUpdateStamp
            // counter, so equal stamps across two different infos must not be read as "no active-DOF change".
            if (!!pnewinfo && (trackingCache.nActiveDOFUpdateStamp != pnewinfo->nActiveDOFUpdateStamp || pinfo != pnewinfo)) {
                if (trackingbody.IsRobot()) {
                    RobotBaseConstPtr probot = OpenRAVE::RaveInterfaceConstCast<RobotBase>(ptrackingbody);
                    if (!!probot) {
                        const RobotBase& robot = *probot;
                        if (pinfo != pnewinfo) {
                            // going to recreate everything in below step anyway, so no need to update collision objects
                            _UpdateActiveLinks(robot);
                        } else {
                            // check for any tracking link changes
                            _vTrackingActiveLinks.resize(robot.GetLinks().size(), 0);
                            // the active links might have changed
                            _linkEnableStatesBitmasks = robot.GetLinkEnableStatesMasks();
                            for (size_t ilink = 0; ilink < robot.GetLinks().size(); ++ilink) {
                                int isLinkActive = 0;
                                FOREACH(itindex, robot.GetActiveDOFIndices()) {
                                    if (robot.DoesAffect(robot.GetJointFromDOFIndex(*itindex)->GetJointIndex(), ilink)) {
                                        isLinkActive = 1;
                                        break;
                                    }
                                }
                                if (!isLinkActive) {
                                    OpenRAVE::DisableLinkStateBit(_linkEnableStatesBitmasks, ilink);
                                }
                                bool bIsActiveLinkEnabled = OpenRAVE::IsLinkStateBitEnabled(_linkEnableStatesBitmasks, ilink) && isLinkActive;

                                if (_vTrackingActiveLinks[ilink] != isLinkActive) {
                                    _vTrackingActiveLinks[ilink] = isLinkActive;
                                    CollisionObjectPtr pcolobj = _fclspace.GetLinkBV(*pnewinfo, robot.GetLinks()[ilink]->GetIndex());
                                    if (bIsActiveLinkEnabled && !!pcolobj) {
                                        fcl::CollisionObject* pColObjRaw = pcolobj.get();
#ifdef FCLRAVE_USE_REPLACEOBJECT
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
                                        SaveCollisionObjectDebugInfos(pColObjRaw);
#endif
                                        if (!!trackingCache.vcolobjs.at(ilink)) {
                                            pmanager->replaceObject(trackingCache.vcolobjs.at(ilink).get(), pColObjRaw, false);
                                        } else {
                                            pmanager->registerObject(pColObjRaw);
                                        }
#else
                                        // no replace
                                        if (!!trackingCache.vcolobjs.at(ilink)) {
                                            pmanager->unregisterObject(trackingCache.vcolobjs.at(ilink).get());
                                        }
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
                                        SaveCollisionObjectDebugInfos(pColObjRaw);
#endif
                                        pmanager->registerObject(pColObjRaw);
#endif
                                        bcallsetup = true;
                                        trackingCache.vcolobjs.at(ilink) = pcolobj;
                                    } else {
                                        if (!!trackingCache.vcolobjs.at(ilink)) {
                                            pmanager->unregisterObject(trackingCache.vcolobjs.at(ilink).get());
                                        }
                                        // a non-null vcolobjs entry means the object is registered in pmanager,
                                        // so an object this branch did not register must not be stored here,
                                        // otherwise the next unregister of this entry has nothing to remove
                                        trackingCache.vcolobjs.at(ilink).reset();
                                    }
                                } else {
                                    if (!bIsActiveLinkEnabled && !!trackingCache.vcolobjs.at(ilink)) {
                                        // RAVELOG_VERBOSE_FORMAT("env=%d %x resetting cached colobj %s %d",
                                        // probot->GetEnv()->GetId()%this%probot->GetName()%ilink);
                                        pmanager->unregisterObject(trackingCache.vcolobjs.at(ilink).get());
                                        trackingCache.vcolobjs.at(ilink).reset();
                                    }
                                }
                            }

                            trackingCache.nActiveDOFUpdateStamp = pnewinfo->nActiveDOFUpdateStamp;
                            trackingCache.linkEnableStatesBitmasks = _linkEnableStatesBitmasks;
                        }
                    }
                }
            }
        }
    }

    FCLSpace::FCLKinBodyInfoPtr pinfo;
    KinBodyConstPtr pbody;
    // Visit only the bodies marked since this manager last synchronized. After Init*Manager the cursor is 0,
    // which visits every body the space has ever marked.
    const uint64_t currentSpaceRevision = _fclspace.GetCurrentRevision();
    const std::vector<uint64_t>& vecBodyRevisions = _fclspace.GetBodyRevisions();
    // nothing was marked since the last call, so only the tracking block above can have work
    const int numBodyIndices = currentSpaceRevision == _nLastSyncRevision ? 0 : (int)std::min(_vecCachedBodies.size(), vecBodyRevisions.size());
    for (int bodyIndexCached = 1; bodyIndexCached < numBodyIndices; ++bodyIndexCached) {
        if (vecBodyRevisions[bodyIndexCached] <= _nLastSyncRevision) {
            continue;
        }
        KinBodyCache& cache = _vecCachedBodies[bodyIndexCached];
        if (cache.vcolobjs.empty() && !cache.IsValid()) {
            continue; // nothing cached, so nothing to update or unregister
        }
        pbody = cache.pwbody.lock();
        if (!pbody || pbody->GetEnvironmentBodyIndex() == 0) {
            // should happen when parts are removed
            // RAVELOG_VERBOSE_FORMAT("env=%d, %u manager contains invalid body %s, removing for now", _fclspace.GetEnvironmentId()%_lastSyncTimeStamp%(!pbody ?
            // std::string() : pbody->GetName()));
            _UnregisterCachedCollisionObjects(cache);
            continue;
        }

        const KinBody& body = *pbody;
        {
            const int bodyIndex = body.GetEnvironmentBodyIndex();
            if (bodyIndexCached != bodyIndex) {
                RAVELOG_WARN_FORMAT(
                    "env=%s body %s has envBodyIndex=%d, but stored at wrong index=%d",
                    body.GetEnv()->GetNameId() % body.GetName() % bodyIndex % bodyIndexCached);
            }
        }

        pinfo = cache.pwinfo.lock();
        const FCLSpace::FCLKinBodyInfoPtr& pnewinfo = _fclspace.GetInfo(body); // necessary in case pinfos were swapped!
        if (!pnewinfo) {
            // the space dropped this body's info (a geometry reload that threw), so the LinkInfos behind our
            // objects are gone. EnsureBodies or the attached-body block re-adds it once the space marks it again
            if (!!ptrackingbody) {
                _vecSkippedAttachedBodyIndices.push_back(bodyIndexCached);
            }
            RAVELOG_VERBOSE_FORMAT(
                "env=%s, %u body %s is no longer tracked by the fcl space, dropping its cached collision objects",
                body.GetEnv()->GetNameId() % _lastSyncTimeStamp % body.GetName());
            _UnregisterCachedCollisionObjects(cache);
            continue;
        }
        if (pinfo != pnewinfo) {
            // everything changed!
            RAVELOG_VERBOSE_FORMAT("%u body %s entire FCLKinBodyInfo changed", _lastSyncTimeStamp % pbody->GetName());
            FOREACH(itcolobj, cache.vcolobjs) {
                if (!!itcolobj->get()) {
                    pmanager->unregisterObject(itcolobj->get());
                }
            }
            cache.vcolobjs.resize(0);
            _AddBody(body, pnewinfo, cache.vcolobjs, cache.linkEnableStatesBitmasks, _bTrackActiveDOF && pbody == ptrackingbody);
            cache.pwinfo = pnewinfo;
            // cache.ResetStamps();
            //  need to update the stamps here so that we do not try to unregisterObject below and get into an error
            cache.nLastStamp = pnewinfo->nLastStamp;
            cache.nLinkUpdateStamp = pnewinfo->nLinkUpdateStamp;
            cache.nGeometryUpdateStamp = pnewinfo->nGeometryUpdateStamp;
            cache.nAttachedBodiesUpdateStamp = -1;
            cache.nActiveDOFUpdateStamp = pnewinfo->nActiveDOFUpdateStamp;
            cache.geometrygroup = pnewinfo->_geometrygroup;
            pinfo = pnewinfo;
            if (_tmpSortedBuffer.size() > 0) {
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
                SaveCollisionObjectDebugInfos();
#endif
                pmanager->registerObjects(_tmpSortedBuffer); // bulk update
                _tmpSortedBuffer.resize(0);
            }
        }

        FCLSpace::FCLKinBodyInfo& kinBodyInfo = *pinfo;
        if (kinBodyInfo.nLinkUpdateStamp != cache.nLinkUpdateStamp) {
            // links changed
            std::vector<uint64_t>& newLinkEnableStates = _linkEnableStatesCache;
            newLinkEnableStates = body.GetLinkEnableStatesMasks();
            if (_bTrackActiveDOF && ptrackingbody == pbody) {
                for (size_t itestlink = 0; itestlink < _vTrackingActiveLinks.size(); ++itestlink) {
                    if (!_vTrackingActiveLinks[itestlink]) {
                        OpenRAVE::DisableLinkStateBit(newLinkEnableStates, itestlink);
                    }
                }
            }

            // uint64_t changed = cache.linkmask ^ newlinkmask;
            // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d), lastsync=%u body %s (%d) for cache changed link %d != %d, linkmask=0x%x",
            // body.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecker()%_lastSyncTimeStamp%body.GetName()%body.GetEnvironmentBodyIndex()%kinBodyInfo.nLinkUpdateStamp%cache.nLinkUpdateStamp%_GetLinkMask(newLinkEnableStates));
            for (uint64_t ilink = 0; ilink < kinBodyInfo.vlinks.size(); ++ilink) {
                uint8_t changed =
                    OpenRAVE::IsLinkStateBitEnabled(cache.linkEnableStatesBitmasks, ilink) != OpenRAVE::IsLinkStateBitEnabled(newLinkEnableStates, ilink);
                if (changed) {
                    if (OpenRAVE::IsLinkStateBitEnabled(newLinkEnableStates, ilink)) {
                        CollisionObjectPtr pcolobj = _fclspace.GetLinkBV(kinBodyInfo, ilink);
                        if (!!pcolobj) {
                            fcl::CollisionObject* pColObjRaw = pcolobj.get();
#ifdef FCLRAVE_USE_REPLACEOBJECT
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
                            SaveCollisionObjectDebugInfos(pColObjRaw);
#endif
                            if (!!cache.vcolobjs.at(ilink)) {
                                pmanager->replaceObject(cache.vcolobjs.at(ilink).get(), pColObjRaw, false);
                            } else {
                                pmanager->registerObject(pColObjRaw);
                            }
#else

                            // no replace
                            if (!!cache.vcolobjs.at(ilink)) {
                                pmanager->unregisterObject(cache.vcolobjs.at(ilink).get());
                            }
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
                            SaveCollisionObjectDebugInfos(pColObjRaw);
#endif
                            pmanager->registerObject(pColObjRaw);
#endif
                            bcallsetup = true;
                        } else {
                            if (!!cache.vcolobjs.at(ilink)) {
                                pmanager->unregisterObject(cache.vcolobjs.at(ilink).get());
                            }
                        }
                        cache.vcolobjs.at(ilink) = pcolobj;
                    } else {
                        if (!!cache.vcolobjs.at(ilink)) {
                            pmanager->unregisterObject(cache.vcolobjs.at(ilink).get());
                            cache.vcolobjs.at(ilink).reset();
                        }
                    }
                }
            }

            cache.linkEnableStatesBitmasks = newLinkEnableStates;
            cache.nLinkUpdateStamp = kinBodyInfo.nLinkUpdateStamp;
        }
        if (kinBodyInfo.nGeometryUpdateStamp != cache.nGeometryUpdateStamp) {

            if (cache.geometrygroup.size() == 0 || cache.geometrygroup != kinBodyInfo._geometrygroup) {
                // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d), lastsync=%u body %s (%d) for cache changed geometry %d != %d, linkmask=0x%x",
                // body.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecker()%_lastSyncTimeStamp%body.GetName()%body.GetEnvironmentBodyIndex()%kinBodyInfo.nGeometryUpdateStamp%cache.nGeometryUpdateStamp%_GetLinkMask(cache.linkEnableStatesBitmasks));
                //  vcolobjs most likely changed
                for (uint64_t ilink = 0; ilink < kinBodyInfo.vlinks.size(); ++ilink) {
                    if (OpenRAVE::IsLinkStateBitEnabled(cache.linkEnableStatesBitmasks, ilink)) {
                        CollisionObjectPtr pcolobj = _fclspace.GetLinkBV(*pinfo, ilink);
                        if (!!pcolobj) {
                            // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d), body %s adding obj %x from link %d",
                            // body.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecker()%body.GetName()%pColObjRaw%ilink);
                            fcl::CollisionObject* pColObjRaw = pcolobj.get();
#ifdef FCLRAVE_USE_REPLACEOBJECT
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
                            SaveCollisionObjectDebugInfos(pColObjRaw);
#endif
                            if (!!cache.vcolobjs.at(ilink)) {
                                // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d), body %s replacing cached obj %x with %x ",
                                // body.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecker()%body.GetName()%cache.vcolobjs.at(ilink).get()%pColObjRaw);
                                pmanager->replaceObject(cache.vcolobjs.at(ilink).get(), pColObjRaw, false);
                            } else {
                                pmanager->registerObject(pColObjRaw);
                            }
#else

                            // no replace
                            if (!!cache.vcolobjs.at(ilink)) {
                                // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d), body %s unregister cached obj %x ",
                                // body.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecker()%body.GetName()%cache.vcolobjs.at(ilink).get());
                                fcl::CollisionObject* ptestobj = cache.vcolobjs.at(ilink).get();
                                pmanager->unregisterObject(cache.vcolobjs.at(ilink).get());
                            }
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
                            SaveCollisionObjectDebugInfos(pColObjRaw);
#endif
                            pmanager->registerObject(pColObjRaw);
#endif
                            bcallsetup = true;
                            cache.vcolobjs.at(ilink) = pcolobj;
                        } else {
                            if (!!cache.vcolobjs.at(ilink)) {
                                // RAVELOG_VERBOSE_FORMAT("env=%d, %x, body %s removing old obj from link %d",
                                // body.GetEnv()->GetId()%this%body.GetName()%ilink);
                                pmanager->unregisterObject(cache.vcolobjs.at(ilink).get());
                                cache.vcolobjs.at(ilink).reset();
                            }
                        }
                    }
                }
                cache.geometrygroup = kinBodyInfo._geometrygroup;
            } else {
                // RAVELOG_VERBOSE_FORMAT("env=%d, %x, lastsync=%u body %s (%d) for cache changed geometry but no update %d != %d, geometrygroup=%s",
                // body.GetEnv()->GetId()%this%_lastSyncTimeStamp%body.GetName()%body.GetEnvironmentBodyIndex()%kinBodyInfo.nGeometryUpdateStamp%cache.nGeometryUpdateStamp%cache.geometrygroup);
            }
            cache.nGeometryUpdateStamp = kinBodyInfo.nGeometryUpdateStamp;
        }
        if (kinBodyInfo.nLastStamp != cache.nLastStamp) {
            if (IS_DEBUGLEVEL(OpenRAVE::Level_Verbose)) {
                // Transform tpose = body.GetTransform();
                // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d) %u body %s (%for cache changed transform %d != %d, num=%d, mask=0x%x, trans=(%.3f, %.3f, %.3f)",
                // body.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecker()%_lastSyncTimeStamp%body.GetName()%body.GetEnvironmentBodyIndex()%kinBodyInfo.nLastStamp%cache.nLastStamp%kinBodyInfo.vlinks.size()%_GetLinkMask(cache.linkEnableStatesBitmasks)%tpose.trans.x%tpose.trans.y%tpose.trans.z);
            }
            // transform changed
            CollisionObjectPtr pcolobj;
            for (uint64_t ilink = 0; ilink < kinBodyInfo.vlinks.size(); ++ilink) {
                if (OpenRAVE::IsLinkStateBitEnabled(cache.linkEnableStatesBitmasks, ilink)) {
                    pcolobj = _fclspace.GetLinkBV(*pinfo, ilink);
                    if (!!pcolobj) {
                        // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d), body %s adding obj %x from link %d",
                        // body.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecker()%body.GetName()%pColObjRaw%ilink);
                        if (cache.vcolobjs.at(ilink) == pcolobj) {
#ifdef FCLRAVE_USE_BULK_UPDATE
                            // same object, so just update
                            pmanager->update(cache.vcolobjs.at(ilink).get(), false);
#else
                            // Performance issue !!
                            pmanager->update(cache.vcolobjs.at(ilink).get());
#endif
                        } else {
                            fcl::CollisionObject* pColObjRaw = pcolobj.get();
#ifdef FCLRAVE_USE_REPLACEOBJECT
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
                            SaveCollisionObjectDebugInfos(pColObjRaw);
#endif

                            // different object, have to replace
                            if (!!cache.vcolobjs.at(ilink)) {
                                // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d), body %s replacing cached obj %x with %x ",
                                // body.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecker()%body.GetName()%cache.vcolobjs.at(ilink).get()%pColObjRaw);
                                pmanager->replaceObject(cache.vcolobjs.at(ilink).get(), pColObjRaw, false);
                            } else {
                                pmanager->registerObject(pColObjRaw);
                            }
#else // FCLRAVE_USE_REPLACEOBJECT

                            // no replace
                            if (!!cache.vcolobjs.at(ilink)) {
                                // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d), body %s unregister cached obj %x ",
                                // body.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecke()%body.GetName()%cache.vcolobjs.at(ilink).get());
                                fcl::CollisionObject* ptestobj = cache.vcolobjs.at(ilink).get();
                                pmanager->unregisterObject(cache.vcolobjs.at(ilink).get());
                            }
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
                            SaveCollisionObjectDebugInfos(pColObjRaw);
#endif
                            pmanager->registerObject(pColObjRaw);
#endif // FCLRAVE_USE_REPLACEOBJECT
                        }

                        bcallsetup = true;
                        cache.vcolobjs.at(ilink) = pcolobj;
                    } else {
                        if (!!cache.vcolobjs.at(ilink)) {
                            // RAVELOG_VERBOSE_FORMAT("env=%d, %x, body %s removing old obj from link %d", body.GetEnv()->GetId()%this%body.GetName()%ilink);
                            pmanager->unregisterObject(cache.vcolobjs.at(ilink).get());
                            cache.vcolobjs.at(ilink).reset();
                        }
                    }
                }
            }

            cache.nLastStamp = kinBodyInfo.nLastStamp;
        }
        if (kinBodyInfo.nAttachedBodiesUpdateStamp != cache.nAttachedBodiesUpdateStamp) {
            // RAVELOG_VERBOSE_FORMAT("env=%d, %u the nAttachedBodiesUpdateStamp changed %d != %d, trackingbody is %s",
            // body.GetEnv()->GetId()%_lastSyncTimeStamp%kinBodyInfo.nAttachedBodiesUpdateStamp%cache.nAttachedBodiesUpdateStamp%(!!ptrackingbody ?
            // trackingbody.GetName() : std::string()));
            //  bodies changed!
            if (!!ptrackingbody) {
                bAttachedBodiesChanged = true;
                _bRetryAttachedBodies = true; // the stamp is consumed below, so a throw before the attached-body block must not lose it
            }

            cache.nAttachedBodiesUpdateStamp = kinBodyInfo.nAttachedBodiesUpdateStamp;
        }
    }
    if (!!ptrackingbody && (bAttachedBodiesChanged || _bRetryAttachedBodies || _IsSkippedAttachedBodyMarked(vecBodyRevisions))) {
        _bRetryAttachedBodies = true; // stays set if anything below throws
        _vecSkippedAttachedBodyIndices.resize(0);
        FilledBodyCachesInvalidator filledBodyCachesInvalidator(*this);
        // since tracking have to update all the bodies
        std::vector<KinBodyPtr>& vecAttachedEnvBodies = _vecAttachedEnvBodiesCache;
        std::vector<int>& vecAttachedEnvBodyIndices = _vecAttachedEnvBodyIndicesCache;
        const EnvironmentBase& env = *ptrackingbody->GetEnv();
        ptrackingbody->GetAttachedEnvironmentBodyIndices(vecAttachedEnvBodyIndices);
        env.GetBodiesFromEnvironmentBodyIndices(vecAttachedEnvBodyIndices, vecAttachedEnvBodies);

        // RAVELOG_VERBOSE_FORMAT("env=%d, %x %u setting %d attached bodies for body %s (%d)",
        // ptrackingbody->GetEnv()->GetId()%this%_lastSyncTimeStamp%attachedBodies.size()%ptrackingbody->GetName()%ptrackingbody->GetEnvironmentBodyIndex());
        //  add any new bodies
        bool vectorSizeIsEnsured = false;
        for (const KinBodyPtr& pattached : vecAttachedEnvBodies) {
            const KinBody& attached = *pattached;
            if (!vectorSizeIsEnsured) {
                EnsureVectorSize(_vecCachedBodies, attached.GetEnv()->GetMaxEnvironmentBodyIndex() + 1);
                vectorSizeIsEnsured = true;
            }
            const int attachedBodyIndex = attached.GetEnvironmentBodyIndex();

            KinBodyCache& cache = _vecCachedBodies.at(attachedBodyIndex);
            if (cache.IsValid()) {
                continue;
            }

            const FCLSpace::FCLKinBodyInfoPtr& pInfo = _fclspace.GetInfo(attached);
            if (!pInfo) {
                // not initialized in this checker, same as the skip in InitBodyManager
                _vecSkippedAttachedBodyIndices.push_back(attachedBodyIndex);
                RAVELOG_VERBOSE_FORMAT(
                    "env=%s, attached body %s is not initialized in this checker, ignoring for now",
                    attached.GetEnv()->GetNameId() % attached.GetName());
                continue;
            }
            const bool bIsTrackingActiveDOF = _bTrackActiveDOF && (pattached == ptrackingbody);
            if (bIsTrackingActiveDOF) {
                // the active DOFs may have changed while the space had no info for this body, and no stamp recorded it
                RobotBaseConstPtr probot = OpenRAVE::RaveInterfaceConstCast<RobotBase>(ptrackingbody);
                if (!!probot) {
                    _UpdateActiveLinks(*probot);
                }
            }
            if (!cache.vcolobjs.empty()) {
                _UnregisterCachedCollisionObjects(cache); // left by a body that was at this index before, same as in EnsureBodies
            }
            // before _AddBody, which fills cache.vcolobjs and can throw part way through
            _vecFilledBodyIndicesCache.push_back(attachedBodyIndex);
            if (_AddBody(attached, pInfo, cache.vcolobjs, _linkEnableStatesBitmasks, bIsTrackingActiveDOF)) {
                bcallsetup = true;
            }
            // RAVELOG_VERBOSE_FORMAT("env=%d, %x (self=%d) %u adding body %s (%d)",
            // cache.GetEnv()->GetId()%this%_fclspace.IsSelfCollisionChecker()%_lastSyncTimeStamp%cache.GetName()%attachedBodyIndex);
            cache.SetBodyData(pattached, pInfo, _linkEnableStatesBitmasks);
            // cache.vcolobjs.swap(vcolobjs);
            //                     else {
            //                         RAVELOG_VERBOSE_FORMAT("env=%d %x could not add attached body %s for tracking body %s",
            //                         trackingbody.GetEnv()->GetId()%this%cache.GetName()%trackingbody.GetName());
            //                     }
        }

        // remove bodies not attached anymore
        for (int cachedBodyIndex = 1; cachedBodyIndex < (int)_vecCachedBodies.size(); ++cachedBodyIndex) {
            KinBodyCache& cache = _vecCachedBodies[cachedBodyIndex];
            KinBodyConstPtr pBody = cache.pwbody.lock();
            // could be the case that the same pointer was re-added to the environment so have to check the environment id
            // make sure we don't need to make this asusmption of body id change when bodies are removed and re-added
            bool isInvalid = !pBody;
            if (!isInvalid) {
                const KinBody& body = *pBody;
                const int currentBodyEnvBodyIndex = body.GetEnvironmentBodyIndex();
                if (currentBodyEnvBodyIndex != cachedBodyIndex) {
                    RAVELOG_WARN_FORMAT(
                        "env=%s body %s has envBodyIndex=%d, but stored at wrong index=%d",
                        body.GetEnv()->GetNameId() % body.GetName() % currentBodyEnvBodyIndex % cachedBodyIndex);
                }
                const vector<int>::const_iterator it = lower_bound(vecAttachedEnvBodyIndices.begin(), vecAttachedEnvBodyIndices.end(), currentBodyEnvBodyIndex);
                isInvalid = (it == vecAttachedEnvBodyIndices.end() || *it != currentBodyEnvBodyIndex) || currentBodyEnvBodyIndex != cachedBodyIndex;
            }
            if (isInvalid) {
                if (!!pBody && IS_DEBUGLEVEL(OpenRAVE::Level_Verbose)) {
                    RAVELOG_VERBOSE_FORMAT("env=%s, %x, %u removing old cache %d", pBody->GetEnv()->GetNameId() % this % _lastSyncTimeStamp % cachedBodyIndex);
                }
                // not in attached bodies so should remove
                _UnregisterCachedCollisionObjects(cache);
            }
        }
        if (_tmpSortedBuffer.size() > 0) {
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
            SaveCollisionObjectDebugInfos();
#endif
            pmanager->registerObjects(_tmpSortedBuffer); // bulk update
            _tmpSortedBuffer.resize(0);
        }
        filledBodyCachesInvalidator.Disarm();
        _bRetryAttachedBodies = false;
    }
    if (_tmpSortedBuffer.size() > 0) {
#ifdef FCLRAVE_DEBUG_COLLISION_OBJECTS
        SaveCollisionObjectDebugInfos();
#endif
        pmanager->registerObjects(_tmpSortedBuffer); // bulk update
    }
    if (bcallsetup) {
        pmanager->setup();
    }
    // advance only after everything above succeeded: at(), _AddBody, registerObjects and setup can all
    // throw, and advancing earlier would drop the marks of every body after the throwing one
    _nLastSyncRevision = currentSpaceRevision;
}

bool FCLCollisionManagerInstance::_AddBody(
    const KinBody& body,
    const FCLSpace::FCLKinBodyInfoPtr& pinfo,
    std::vector<CollisionObjectPtr>& vcolobjs,
    std::vector<uint64_t>& linkEnableStatesBitmasks,
    bool bTrackActiveDOF) {
    // reset so that existing collision objects can go away
    for (CollisionObjectPtr& pcolObj : vcolobjs) {
        pcolObj.reset();
    }
    vcolobjs.resize(body.GetLinks().size(), CollisionObjectPtr());
    bool bsetUpdateStamp = false;
    linkEnableStatesBitmasks = body.GetLinkEnableStatesMasks();
    for (const KinBody::LinkPtr& plink : body.GetLinks()) {
        const KinBody::Link& link = *plink;
        const int linkIndex = link.GetIndex();

        if (bTrackActiveDOF && !_vTrackingActiveLinks.at(linkIndex)) {
            OpenRAVE::DisableLinkStateBit(linkEnableStatesBitmasks, linkIndex);
        }
        if (OpenRAVE::IsLinkStateBitEnabled(linkEnableStatesBitmasks, linkIndex)) {
            // pinfo->vlinks.at(linkIndex).listRegisteredManagers.push_back(shared_from_this());

            CollisionObjectPtr pcol = _fclspace.GetLinkBV(*pinfo, linkIndex);
            if (!!pcol) {
                CollisionGroup::const_iterator it = std::lower_bound(_tmpSortedBuffer.begin(), _tmpSortedBuffer.end(), pcol.get());
                // keep _tmpSortedBuffer sorted so that we can efficiently search
                if (it == _tmpSortedBuffer.end() || *it != pcol.get()) {
                    _tmpSortedBuffer.insert(it, pcol.get());
                } else {
                    RAVELOG_WARN_FORMAT("env=%s body %s link %s is added multiple times", body.GetEnv()->GetNameId() % body.GetName() % link.GetName());
                }
                vcolobjs[linkIndex] = std::move(pcol);
                bsetUpdateStamp = true;
            }
        }
    }
    return bsetUpdateStamp;
}

void FCLCollisionManagerInstance::_UnregisterCachedCollisionObjects(KinBodyCache& cache) {
    FOREACH(itcolobj, cache.vcolobjs) {
        if (!!itcolobj->get()) {
            pmanager->unregisterObject(itcolobj->get());
        }
    }
    cache.vcolobjs.resize(0); // has to happen before Invalidate, which warns on a non-empty vcolobjs
    cache.Invalidate();
}

void FCLCollisionManagerInstance::_ResetChangeCursors() {
    _nLastSyncRevision = 0;
    _nLastEnsureBodiesRevision = 0;
    _bRetryAttachedBodies = false;
    _vecSkippedAttachedBodyIndices.resize(0);
}

bool FCLCollisionManagerInstance::_IsSkippedAttachedBodyMarked(const std::vector<uint64_t>& vecBodyRevisions) const {
    for (int bodyIndex : _vecSkippedAttachedBodyIndices) {
        if (bodyIndex < (int)vecBodyRevisions.size() && vecBodyRevisions[bodyIndex] > _nLastSyncRevision) {
            return true;
        }
    }
    return false;
}

FCLCollisionManagerInstance::FilledBodyCachesInvalidator::~FilledBodyCachesInvalidator() {
    if (!_bIsArmed) {
        return;
    }
    for (int bodyIndex : _manager._vecFilledBodyIndicesCache) {
        KinBodyCache& cache = _manager._vecCachedBodies[bodyIndex];
        cache.vcolobjs.resize(0);
        cache.Invalidate();
    }
    _manager._tmpSortedBuffer.resize(0);
}

void FCLCollisionManagerInstance::_UpdateActiveLinks(const RobotBase& robot) {
    _vTrackingActiveLinks.resize(robot.GetLinks().size());
    for (size_t i = 0; i < robot.GetLinks().size(); ++i) {
        int isLinkActive = 0;
        FOREACH(itindex, robot.GetActiveDOFIndices()) {
            if (robot.DoesAffect(robot.GetJointFromDOFIndex(*itindex)->GetJointIndex(), i)) {
                isLinkActive = 1;
                break;
            }
        }
        _vTrackingActiveLinks[i] = isLinkActive;
    }
}

} // namespace fclrave
