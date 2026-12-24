// -*- coding: utf-8 -*-
// Copyright (C) 2012-2016 Rosen Diankov, Gustavo Puche, OpenGrasp Team
//
// OpenRAVE Qt/OpenSceneGraph Viewer is licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
/*! --------------------------------------------------------------------
   \file   Item.cpp
   \brief  Abstract base class for an Item
   -------------------------------------------------------------------- */
#include "qtosg.h"
#include "osgrenderitem.h"
#include "osglodlabel.h"
#include <osgUtil/SmoothingVisitor>
#include <osgUtil/TransformAttributeFunctor>
#include <osgDB/Registry>
#include <osgDB/SharedStateManager>
#include <osg/BlendFunc>
#include <osg/PolygonOffset>
#include <osg/LineStipple>
#include <osg/Depth>

namespace qtosgrave {

OSGGroupPtr CreateOSGXYZAxes(double len, double axisthickness)
{
    osg::Vec4f colors[] = {
        osg::Vec4f(0,0,1,1),
        osg::Vec4f(0,1,0,1),
        osg::Vec4f(1,0,0,1)
    };
    osg::Quat rotations[] = {
        osg::Quat(0, osg::Vec3f(0,0,1)),
        osg::Quat(-M_PI/2.0, osg::Vec3f(1,0,0)),
        osg::Quat(M_PI/2.0, osg::Vec3f(0,1,0))
    };

    OSGGroupPtr proot = new osg::Group();

    // add 3 cylinder+cone axes
    for(int i = 0; i < 3; ++i) {
        osg::ref_ptr<osg::MatrixTransform> psep = new osg::MatrixTransform();
        //psep->setMatrix(osg::Matrix::translate(-16.0f,-16.0f,-16.0f));

        // set a diffuse color
        osg::ref_ptr<osg::StateSet> state = psep->getOrCreateStateSet();
        osg::ref_ptr<osg::Material> mat = new osg::Material;
        mat->setDiffuse(osg::Material::FRONT, colors[i]);
        mat->setAmbient(osg::Material::FRONT, colors[i]);
        state->setAttribute( mat );

        osg::Matrix matrix;
        osg::ref_ptr<osg::MatrixTransform> protation = new osg::MatrixTransform();
        matrix.makeRotate(rotations[i]);
        protation->setMatrix(matrix);

        matrix.makeIdentity();
        osg::ref_ptr<osg::MatrixTransform> pcyltrans = new osg::MatrixTransform();
        matrix.setTrans(osg::Vec3f(0,0,0.5*len));
        pcyltrans->setMatrix(matrix);

        // make SoCylinder point towards z, not y
        osg::ref_ptr<osg::Cylinder> cy = new osg::Cylinder();
        cy->setRadius(axisthickness);
        cy->setHeight(len);
        osg::ref_ptr<osg::Geode> gcyl = new osg::Geode;
        osg::ref_ptr<osg::ShapeDrawable> sdcyl = new osg::ShapeDrawable(cy);
        sdcyl->setColor(colors[i]);
        gcyl->addDrawable(sdcyl.get());

        osg::ref_ptr<osg::Cone> cone = new osg::Cone();
        cone->setRadius(axisthickness*2);
        cone->setHeight(len*0.25);

        osg::ref_ptr<osg::Geode> gcone = new osg::Geode;
        osg::ref_ptr<osg::ShapeDrawable> sdcone = new osg::ShapeDrawable(cone);
        gcone->addDrawable(sdcone.get());
        sdcone->setColor(colors[i]);

        matrix.makeIdentity();
        osg::ref_ptr<osg::MatrixTransform> pconetrans = new osg::MatrixTransform();
        matrix.setTrans(osg::Vec3f(0,0,len));
        pconetrans->setMatrix(matrix);

        psep->addChild(protation);
        protation->addChild(pcyltrans);
        pcyltrans->addChild(gcyl.get());
        protation->addChild(pconetrans);
        pconetrans->addChild(gcone.get());
        proot->addChild(psep);
    }

    return proot;
}


// Visitor to return the coordinates of a node with respect to another node
class WorldCoordOfNodeVisitor : public osg::NodeVisitor
{
public:
    WorldCoordOfNodeVisitor(OSGNodePtr osgSceneRoot) : osg::NodeVisitor(NodeVisitor::TRAVERSE_PARENTS), _osgSceneRoot(osgSceneRoot), done(false) {
    }
    virtual void apply(osg::Node &node) {
        if( !done ) {
            std::vector<OSGNodePtr>::const_iterator itNode = std::find(_seenNodes.begin(), _seenNodes.end(), &node);
            if ( itNode != _seenNodes.end() ) {
                // node path is a cycle, so set world coordinate to identity since there is no root node
                wcMatrix.makeIdentity();
                done = true;
                _seenNodes.clear();
            }
            else if( &node == _osgSceneRoot.get() ) {
                // found the path, so get the world coordinate system
                wcMatrix.set( osg::computeLocalToWorld(getNodePath()));
                done = true;
                _seenNodes.clear();
            }
            else {
                _seenNodes.emplace_back(&node);
                traverse(node);
            }
        }
    }

    void Reset() {
        done = false;
        wcMatrix.makeIdentity();
        _seenNodes.clear();
    }

    bool IsDone() {
        return done;
    }

    osg::Matrix wcMatrix;
private:
    OSGNodePtr _osgSceneRoot;
    std::vector<OSGNodePtr> _seenNodes;
    bool done;
};

Item::Item(OSGGroupPtr osgSceneRoot, OSGGroupPtr osgFigureRoot) : _osgSceneRoot(osgSceneRoot), _osgFigureRoot(osgFigureRoot)
{
    // set up the Inventor nodes
    _osgWorldTransform = new osg::MatrixTransform;
    _osgdata = new osg::Group();
    _osgWorldTransform->addChild(_osgdata);

    _osgSceneRoot->addChild(_osgWorldTransform);
}

Item::~Item()
{
    _osgSceneRoot->removeChild(_osgWorldTransform); // should remove all references
}

bool Item::ContainsOSGNode(OSGNodePtr pNode)
{
    FindNode search(pNode);
    search.apply(*_osgWorldTransform);
    return search.IsFound();
}

void Item::SetVisualizationMode(const std::string& visualizationmode)
{
    if( _visualizationmode != visualizationmode ) {

        // have to undo the previous mode
        if( !!_osgwireframe ) {
            _osgWorldTransform->removeChild(_osgwireframe);
            _osgwireframe.release();
        }

        // start the new node
        _visualizationmode = visualizationmode;

        if( _visualizationmode == "selected" ) {
            _osgwireframe = new osg::Group;
            _osgWorldTransform->addChild(_osgwireframe);
            _osgwireframe->addChild(_osgdata);

            // set up the state so that the underlying color is not seen through
            // and that the drawing mode is changed to wireframe, and a polygon offset
            // is added to ensure that we see the wireframe itself, and turn off
            // so texturing too.
            osg::ref_ptr<osg::StateSet> stateset = new osg::StateSet;
            osg::ref_ptr<osg::PolygonOffset> polyoffset = new osg::PolygonOffset;
            polyoffset->setFactor(-1.0f);
            polyoffset->setUnits(-1.0f);
            osg::ref_ptr<osg::PolygonMode> polymode = new osg::PolygonMode;
            polymode->setMode(osg::PolygonMode::FRONT_AND_BACK,osg::PolygonMode::LINE);
            stateset->setAttributeAndModes(polyoffset,osg::StateAttribute::OVERRIDE|osg::StateAttribute::ON);
            stateset->setAttributeAndModes(polymode,osg::StateAttribute::OVERRIDE|osg::StateAttribute::ON);

#if 1
            osg::ref_ptr<osg::Material> material = new osg::Material;
            material->setDiffuse(osg::Material::FRONT_AND_BACK,osg::Vec4f(0,1,0,1));
            material->setAmbient(osg::Material::FRONT_AND_BACK,osg::Vec4f(0,1,0,1));

            stateset->setAttributeAndModes(material,osg::StateAttribute::OVERRIDE|osg::StateAttribute::ON);
            stateset->setMode(GL_LIGHTING,osg::StateAttribute::OVERRIDE|osg::StateAttribute::OFF);
#else
            // version which sets the color of the wireframe.
            osg::ref_ptr<osg::Material> material = new osg::Material;
            material->setColorMode(osg::Material::OFF); // switch glColor usage off
            // turn all lighting off
            material->setAmbient(osg::Material::FRONT_AND_BACK, osg::Vec4(0.0,0.0f,0.0f,1.0f));
            material->setDiffuse(osg::Material::FRONT_AND_BACK, osg::Vec4(0.0,0.0f,0.0f,1.0f));
            material->setSpecular(osg::Material::FRONT_AND_BACK, osg::Vec4(0.0,0.0f,0.0f,1.0f));
            // except emission... in which we set the color we desire
            material->setEmission(osg::Material::FRONT_AND_BACK, osg::Vec4(0.0,1.0f,0.0f,1.0f));
            stateset->setAttributeAndModes(material,osg::StateAttribute::OVERRIDE|osg::StateAttribute::ON);
            stateset->setMode(GL_LIGHTING,osg::StateAttribute::OVERRIDE|osg::StateAttribute::ON);
#endif

            stateset->setTextureMode(0,GL_TEXTURE_2D,osg::StateAttribute::OVERRIDE|osg::StateAttribute::OFF);

            osg::ref_ptr<osg::LineStipple> linestipple = new osg::LineStipple;
            linestipple->setFactor(1);
            linestipple->setPattern(0xf0f0);
            stateset->setAttributeAndModes(linestipple,osg::StateAttribute::OVERRIDE|osg::StateAttribute::ON);

            _osgwireframe->setStateSet(stateset);
        }
        else if( _visualizationmode.size() > 0 ) {
            RAVELOG_INFO_FORMAT("unknown visualization type %s", visualizationmode);
        }
    }
}

/// KinBodyItem class
/// \brief Applies matrix to the vertices and normals of every geometry under node, so no transform node is needed above it.
///
/// Returns false without modifying anything if the subgraph contains transforms or shared drawables, which cannot be baked in place.
static bool _BakeTransformIntoGeometries(osg::Node& node, const osg::Matrix& matrix)
{
    class GeometryCollector : public osg::NodeVisitor
    {
public:
        GeometryCollector() : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN) {
        }
        virtual void apply(osg::Transform& transform) {
            bBakeable = false;
        }
        virtual void apply(osg::Drawable& drawable) {
            osg::Geometry* geometry = drawable.asGeometry();
            if( !geometry || geometry->getNumParents() != 1 ) {
                bBakeable = false;
                return;
            }
            vgeometries.push_back(geometry);
        }
        bool bBakeable = true;
        std::vector<osg::Geometry*> vgeometries;
    } collector;
    node.accept(collector);
    if( !collector.bBakeable ) {
        return false;
    }

    osgUtil::TransformAttributeFunctor functor(matrix);
    for(osg::Geometry* geometry : collector.vgeometries) {
        geometry->accept(functor);
        if( !!geometry->getVertexArray() ) {
            geometry->getVertexArray()->dirty();
        }
        if( !!geometry->getNormalArray() ) {
            geometry->getNormalArray()->dirty();
        }
        geometry->dirtyBound();
    }
    return true;
}

KinBodyItem::KinBodyItem(OSGGroupPtr osgSceneRoot, OSGGroupPtr osgFigureRoot, KinBodyPtr pbody, ViewGeometry viewmode) : Item(osgSceneRoot, osgFigureRoot), _viewmode(viewmode)
{
    BOOST_ASSERT( !!pbody );
    _pbody = pbody;
    bGrabbed = false;
    _bSceneGraphModified = true;
    _bLastUpdateUsedDefaultHierarchy = false;
    _userdata = 0;
    _bReload = false;
    _bDrawStateChanged = false;

    _environmentid = pbody->GetEnvironmentBodyIndex();
    _geometrycallback = pbody->RegisterChangeCallback(KinBody::Prop_LinkGeometry, boost::bind(&KinBodyItem::_HandleGeometryChangedCallback,this));
    _drawcallback = pbody->RegisterChangeCallback(KinBody::Prop_LinkDraw, boost::bind(&KinBodyItem::_HandleDrawChangedCallback,this));
}

KinBodyItem::~KinBodyItem()
{
    _veclinks.clear();
}

void KinBodyItem::Load()
{
    _osgWorldTransform->setUserData(new OSGItemUserData(shared_from_this()));

    // Sets name of Robot or Kinbody
    _osgdata->setName(_pbody->GetName());
    _osgdata->removeChildren(0, _osgdata->getNumChildren()); // have to remove all the children before creating a new mesh

    _veclinks.resize(0);
    _vecgeoms.resize(_pbody->GetLinks().size());

    Transform tbody = _pbody->GetTransform();
    Transform tbodyinv = tbody.inverse();
    SetMatrixTransform(*_osgWorldTransform, tbody);

    //  Extract geometry
    FOREACHC(itlink, _pbody->GetLinks()) {
        KinBody::LinkPtr porlink = *itlink;
        OSGGroupPtr posglinkroot = new osg::Group();
        posglinkroot->setName(str(boost::format("link%d")%porlink->GetIndex()));

        OSGMatrixTransformPtr posglinktrans = new osg::MatrixTransform();
        SetMatrixTransform(*posglinktrans, tbodyinv * porlink->GetTransform());
        posglinktrans->setName(str(boost::format("link%dtrans")%porlink->GetIndex()));

        posglinkroot->addChild(posglinktrans);

//        std::vector< boost::shared_ptr<KinBody::Link> > vParentLinks;
//        porlink->GetParentLinks(vParentLinks);
//        if( vParentLinks.size() > 0 ) {
//            // need to set transform with respect to parent since osg transforms
//            SetMatrixTransform(*posglink, vParentLinks[0]->GetTransform().inverse() * porlink->GetTransform());
//        }
//        else {
//            // no parent, so use the root link's transform
//
//        }

        _veclinks.push_back(LinkNodes(posglinkroot, posglinktrans));
        size_t linkindex = itlink - _pbody->GetLinks().begin();
        _vecgeoms.at(linkindex).resize(0);

        for(size_t igeom = 0; igeom < porlink->GetGeometries().size(); ++igeom) {
            _vecgeoms[linkindex].push_back( GeomNodes(new osg::Group(), new osg::MatrixTransform()) );
            KinBody::Link::GeometryPtr orgeom = porlink->GetGeometries()[igeom];
            if( !orgeom->IsVisible() && _viewmode == VG_RenderOnly ) {
                continue;
            }

            OSGGroupPtr pgeometrydata;
            OSGMatrixTransformPtr pgeometryroot = new osg::MatrixTransform();
            SetMatrixTransform(*pgeometryroot, orgeom->GetTransform());

            // open
            bool bSucceeded = false;
            if( _viewmode == VG_RenderOnly || _viewmode == VG_RenderCollision ) {
                string extension;
                if( orgeom->GetRenderFilename().find("__norenderif__:") == 0 ) {
                    string ignoreextension = orgeom->GetRenderFilename().substr(15);
                    if( ignoreextension == "wrl" || extension == "iv" || extension == "vrml" ) {
                        continue;
                    }
                }
                if( orgeom->GetRenderFilename().find_last_of('.') != string::npos ) {
                    extension = orgeom->GetRenderFilename().substr(orgeom->GetRenderFilename().find_last_of('.')+1);
                    std::transform(extension.begin(), extension.end(), extension.begin(), ::tolower);
                }
                if( extension == "wrl" || extension == "iv" || extension == "vrml" ) {
                    OSGNodePtr loadedModel;
                    osg::Matrix mRotate, mS;

                    mRotate.makeRotate(-osg::PI/2,osg::Vec3f(1.0f,0.0f,0.0f));

                    mS.makeScale(orgeom->GetRenderScale().x, orgeom->GetRenderScale().y, orgeom->GetRenderScale().z);

                    pgeometryroot->preMult(mS);
                    pgeometryroot->preMult(mRotate);

                    loadedModel = osgDB::readNodeFile(orgeom->GetRenderFilename());

                    pgeometrydata = loadedModel->asGroup();
                    osg::ref_ptr<osg::StateSet> state = pgeometrydata->getOrCreateStateSet();
                    state->setMode(GL_RESCALE_NORMAL,osg::StateAttribute::ON);

                    bSucceeded = true;
                }
            }

            if( !bSucceeded || _viewmode == VG_RenderCollision ) {
                float x,y,z,w;

                osg::ref_ptr<osg::Material> mat = new osg::Material;
                float transparency = orgeom->GetTransparency();
                if( _viewmode == VG_RenderCollision && (bSucceeded || !orgeom->IsVisible()) ) {
                    mat->setDiffuse(osg::Material::FRONT_AND_BACK,osg::Vec4f(0.6f,0.6f,1.0f,1.0f));
                    mat->setAmbient(osg::Material::FRONT_AND_BACK,osg::Vec4f(0.4f,0.4f,1.0f,1.0f));
                    transparency = 0.5f;
                }

                // create custom
                if( !pgeometrydata ) {
                    pgeometrydata = new osg::Group();
                }

                // set a diffuse color
                osg::ref_ptr<osg::StateSet> state = pgeometrydata->getOrCreateStateSet();

                x = orgeom->GetDiffuseColor().x;
                y = orgeom->GetDiffuseColor().y;
                z = orgeom->GetDiffuseColor().z;
                w = 1;

                mat->setDiffuse( osg::Material::FRONT, osg::Vec4f(x,y,z,w) );

                x = orgeom->GetAmbientColor().x;
                y = orgeom->GetAmbientColor().y;
                z = orgeom->GetAmbientColor().z;
                w = 1.0f;

                mat->setAmbient( osg::Material::FRONT_AND_BACK, osg::Vec4f(x,y,z,w) );

                //mat->setShininess( osg::Material::FRONT, 25.0);
                mat->setEmission(osg::Material::FRONT, osg::Vec4(0.0, 0.0, 0.0, 1.0));

                // getting the object to be displayed with transparency
                if (transparency > 0) {
                    mat->setTransparency(osg::Material::FRONT_AND_BACK, transparency);
                    state->setAttributeAndModes(new osg::BlendFunc(osg::BlendFunc::SRC_ALPHA, osg::BlendFunc::ONE_MINUS_SRC_ALPHA ));

                    //state->setAttribute(mat,osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
                    //state->setRenderBinDetails(0, "transparent");
                    //ss->setRenderBinDetails(10, "RenderBin", osg::StateSet::USE_RENDERBIN_DETAILS);

                    // Enable blending, select transparent bin.
                    state->setMode( GL_BLEND, osg::StateAttribute::ON );
                    state->setRenderingHint( osg::StateSet::TRANSPARENT_BIN );

                    // Enable depth test so that an opaque polygon will occlude a transparent one behind it.
                    state->setMode( GL_DEPTH_TEST, osg::StateAttribute::ON );

                    // Conversely, disable writing to depth buffer so that
                    // a transparent polygon will allow polygons behind it to shine thru.
                    // OSG renders transparent polygons after opaque ones.
                    osg::Depth* depth = new osg::Depth;
                    depth->setWriteMask( false );
                    state->setAttributeAndModes( depth, osg::StateAttribute::ON );

                    // Disable conflicting modes.
                    state->setMode( GL_LIGHTING, osg::StateAttribute::OFF );
                }
                state->setAttributeAndModes(mat, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
                //pgeometrydata->setStateSet(state);

                switch(orgeom->GetType()) {
                //  Geometry is defined like a Sphere
                case GT_Sphere: {
                    osg::Sphere* s = new osg::Sphere();
                    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
                    s->setRadius(orgeom->GetSphereRadius());
                    osg::ref_ptr<osg::ShapeDrawable> sd = new osg::ShapeDrawable(s);
                    geode->addDrawable(sd.get());

                    pgeometrydata->addChild(geode.get());
                    break;
                }
                //  Geometry is defined like a Box
                case GT_Box: {
                    Vector v;
                    osg::ref_ptr<osg::Box> box = new osg::Box();
                    box->setHalfLengths(osg::Vec3f(orgeom->GetBoxExtents().x,orgeom->GetBoxExtents().y,orgeom->GetBoxExtents().z));

                    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
                    osg::ref_ptr<osg::ShapeDrawable> sd = new osg::ShapeDrawable(box.get());
                    geode->addDrawable(sd.get());

                    pgeometrydata->addChild(geode.get());
                    break;
                }
                //  Geometry is defined like a Cylinder
                case GT_Cylinder: {
                    // make SoCylinder point towards z, not y
                    osg::Cylinder* cy = new osg::Cylinder();
                    cy->setRadius(orgeom->GetCylinderRadius());
                    cy->setHeight(orgeom->GetCylinderHeight());
                    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
                    osg::ref_ptr<osg::ShapeDrawable> sd = new osg::ShapeDrawable(cy);
                    geode->addDrawable(sd.get());
                    pgeometrydata->addChild(geode.get());
                    break;
                }
                case GT_Capsule: {
                    // make SoCylinder point towards z, not y
                    osg::Capsule* cy = new osg::Capsule();
                    cy->setRadius(orgeom->GetCapsuleRadius());
                    cy->setHeight(orgeom->GetCapsuleHeight());
                    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
                    osg::ref_ptr<osg::ShapeDrawable> sd = new osg::ShapeDrawable(cy);
                    geode->addDrawable(sd.get());
                    pgeometrydata->addChild(geode.get());
                    break;
                }
                //  Extract geometry from collision Mesh
                case GT_Prism:
                case GT_ConicalFrustum:
                case GT_Axial:
                case GT_Cage:
                case GT_Container:
                case GT_TriMesh: {
                    // make triangleMesh
                    osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;

                    //geom->setColorBinding(osg::Geometry::BIND_OVERALL); // need to call geom->setColorArray first

                    const TriMesh& mesh = orgeom->GetCollisionMesh();
                    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array();
                    vertices->reserveArray(mesh.vertices.size());
                    for(size_t i = 0; i < mesh.vertices.size(); ++i) {
                        RaveVector<float> v = mesh.vertices[i];
                        vertices->push_back(osg::Vec3(v.x, v.y, v.z));
                    }
                    geom->setVertexArray(vertices.get());


                    osg::DrawElementsUInt* geom_prim = new osg::DrawElementsUInt(osg::PrimitiveSet::TRIANGLES, mesh.indices.size());
                    for(size_t i = 0; i < mesh.indices.size(); ++i) {
                        (*geom_prim)[i] = mesh.indices[i];
                    }
                    geom->addPrimitiveSet(geom_prim);

                    // Enable VBOs for performance
                    geom->setUseVertexBufferObjects(true);

                    osgUtil::SmoothingVisitor::smooth(*geom); // compute vertex normals
                    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
                    geode->addDrawable(geom);
                    pgeometrydata->addChild(geode);

                    if(orgeom->GetType() == GT_TriMesh || orgeom->GetType() == GT_Axial || orgeom->GetType() == GT_ConicalFrustum){
                        // CropContainerMargins and CropContainerEmptyMargins only exists in GT_Cage and GT_Container
                        break;
                    }

                    float zOffset = 0;
                    // For container and cage, compute the height of the base as zOffset
                    if (orgeom->GetType() == GT_Container) {
                        zOffset = orgeom->GetContainerOuterExtents().z - orgeom->GetContainerInnerExtents().z;
                    } else if (orgeom->GetType() == GT_Cage) {
                        zOffset = orgeom->GetCageBaseExtents().z * 2;
                    }
                    std::pair<std::string, std::string> linkGeometryNames(porlink->GetName(), orgeom->GetName());
                    if (_visibleCropContainerMargins.count(linkGeometryNames) != 0) {
                        DrawCropContainerMargins(
                            pgeometrydata,
                            zOffset,
                            orgeom->GetContainerInnerExtents(),
                            orgeom->GetNegativeCropContainerMargins(),
                            orgeom->GetPositiveCropContainerMargins(),
                            RaveVector<float>(0, 0.8, 0), // green
                            0.75
                        );
                        _cropContainerMarginsLabel = _pbody->GetEnv()->drawlabel("Crop container margins", 
                            _pbody->GetTransform().trans +
                            // put label on top, at (+x, +y) corner
                            RaveVector<float>(
                                (orgeom->GetContainerInnerExtents().x - orgeom->GetNegativeCropContainerMargins().x - orgeom->GetPositiveCropContainerMargins().x) * 0.5,
                                (orgeom->GetContainerInnerExtents().y - orgeom->GetNegativeCropContainerMargins().y - orgeom->GetPositiveCropContainerMargins().y) * 0.5,
                                orgeom->GetContainerInnerExtents().z - orgeom->GetNegativeCropContainerMargins().z - orgeom->GetPositiveCropContainerMargins().z + zOffset
                            ) +
                            // adjust for length of the label
                            RaveVector<float>(-0.025, -0.28, 0),
                            // green color
                            RaveVector<float>(0, 0.8, 0, 1)
                        );
                    }

                    if (_visibleCropContainerEmptyMargins.count(linkGeometryNames) != 0) {
                        DrawCropContainerMargins(
                            pgeometrydata,
                            zOffset,
                            orgeom->GetContainerInnerExtents(),
                            orgeom->GetNegativeCropContainerEmptyMargins(),
                            orgeom->GetPositiveCropContainerEmptyMargins(),
                            RaveVector<float>(0.5, 0, 0.5), // purple
                            0.25
                        );
                        _cropContainerEmptyMarginsLabel = _pbody->GetEnv()->drawlabel("Crop container empty margins", 
                            _pbody->GetTransform().trans +
                            // put label on top, at (-x, -y) corner
                            RaveVector<float>(
                                -(orgeom->GetContainerInnerExtents().x - orgeom->GetNegativeCropContainerEmptyMargins().x - orgeom->GetPositiveCropContainerEmptyMargins().x) * 0.5,
                                -(orgeom->GetContainerInnerExtents().y - orgeom->GetNegativeCropContainerEmptyMargins().y - orgeom->GetPositiveCropContainerEmptyMargins().y) * 0.5,
                                orgeom->GetContainerInnerExtents().z - orgeom->GetNegativeCropContainerEmptyMargins().z - orgeom->GetPositiveCropContainerEmptyMargins().z + zOffset
                            ) +
                            // adjust for length of the label
                            RaveVector<float>(0.025, 0.35, 0),
                            // purple color
                            RaveVector<float>(0.5, 0, 0.5, 1)
                        );
                    }

                    break;
                }
                // Board is a Box, dots are a separate Mesh from the board's collision Mesh
                case GT_CalibrationBoard: {
                    // Make board
                    Vector v;
                    osg::ref_ptr<osg::Box> board = new osg::Box();
                    board->setCenter(osg::Vec3f(0, 0, -orgeom->GetBoxExtents().z));
                    board->setHalfLengths(osg::Vec3f(orgeom->GetBoxExtents().x,orgeom->GetBoxExtents().y,orgeom->GetBoxExtents().z));

                    // Make dot mesh
                    osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;

                    TriMesh mesh = TriMesh();
                    orgeom->GetCalibrationBoardDotMesh(mesh);
                    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array();
                    vertices->reserveArray(mesh.vertices.size());
                    for(size_t i = 0; i < mesh.vertices.size(); ++i) {
                        RaveVector<float> rv = mesh.vertices[i];
                        vertices->push_back(osg::Vec3(rv.x, rv.y, rv.z));
                    }
                    geom->setVertexArray(vertices.get());

                    osg::DrawElementsUInt* geom_prim = new osg::DrawElementsUInt(osg::PrimitiveSet::TRIANGLES, mesh.indices.size());
                    for(size_t i = 0; i < mesh.indices.size(); ++i) {
                        (*geom_prim)[i] = mesh.indices[i];
                    }
                    geom->addPrimitiveSet(geom_prim);
                    osgUtil::SmoothingVisitor::smooth(*geom);

                    // Set color of dot grid mesh
                    RaveVector<float> dotColor = orgeom->GetCalibrationBoardDotColor();
                    osg::ref_ptr<osg::Material> dotMat = new osg::Material;
                    dotMat->setDiffuse( osg::Material::FRONT, osg::Vec4(dotColor.x,dotColor.y,dotColor.z,1) );
                    dotMat->setAmbient( osg::Material::FRONT_AND_BACK, osg::Vec4f(x,y,z,1) );
                    dotMat->setEmission(osg::Material::FRONT, osg::Vec4(0.0, 0.0, 0.0, 1.0));
                    
                    // Place the two parts into the same pgeometrydata
                    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
                    osg::ref_ptr<osg::ShapeDrawable> sd = new osg::ShapeDrawable(board.get());
                    geode->addDrawable(sd.get());
                    osg::ref_ptr<osg::Geode> geode2 = new osg::Geode;
                    geode2->addDrawable(geom);
                    osg::ref_ptr<osg::StateSet> geode2state = geode2->getOrCreateStateSet();
                    geode2state->setAttributeAndModes(dotMat, osg::StateAttribute::ON | osg::StateAttribute::PROTECTED);

                    pgeometrydata->addChild(geode.get());
                    pgeometrydata->addChild(geode2.get());
                    break;
                }
                default:
                    break;
                }
            }

            if( !!pgeometrydata ) {
                //RAVELOG_VERBOSE_FORMAT("creating geom %s:%d", (*itlink)->GetName()%igeom);
                pgeometrydata->setName(str(boost::format("geomdata%d")%igeom));

                // The geometry offset is fixed relative to the link, and Load runs again whenever the geometry changes, so bake it into the vertices.
                // Every MatrixTransform costs a model view push and frustum transform on every cull, which dominates cull time for large scenes.
                OSGGroupPtr pgeometrynode = pgeometrydata;
                if( !_BakeTransformIntoGeometries(*pgeometrydata, pgeometryroot->getMatrix()) ) {
                    pgeometryroot->addChild(pgeometrydata);
                    pgeometryroot->setName(str(boost::format("geom%d")%igeom));
                    pgeometrynode = pgeometryroot;
                }
                posglinktrans->addChild(pgeometrynode);

                _vecgeoms[linkindex][igeom] = GeomNodes(pgeometrydata, pgeometrynode); // overwrite
            }
        }

        // Build the translucent safety-geometry overlay for this link. It is rendered in addition to
        // the active geometries; each safety geometry shows according to its own _bVisible flag.
        _AddSafetyGeometryOverlay(porlink, posglinktrans);
    }

    //  Is an object without joints
    std::vector<uint8_t> addedlinks(_pbody->GetLinks().size(), 0);

    //  Assemble link hierarchy
    FOREACH(itjoint, _pbody->GetDependencyOrderedJoints()) {
        if( addedlinks[(*itjoint)->GetHierarchyChildLink()->GetIndex()] == 0 ) {
            OSGGroupPtr parent = _veclinks.at((*itjoint)->GetHierarchyParentLink()->GetIndex()).first;
            OSGGroupPtr child = _veclinks.at(((*itjoint)->GetHierarchyChildLink()->GetIndex())).first;
            parent->addChild(child);
            addedlinks.at((*itjoint)->GetHierarchyChildLink()->GetIndex()) = 1;
        }
        else {
            // already set, cannot set twice...
        }
    }

    //  Assemble passive joints
    FOREACH(itjoint, _pbody->GetPassiveJoints()) {
        if( addedlinks[(*itjoint)->GetHierarchyChildLink()->GetIndex()] == 0 ) {
            OSGGroupPtr parent = _veclinks.at((*itjoint)->GetHierarchyParentLink()->GetIndex()).first;
            OSGGroupPtr child = _veclinks.at((*itjoint)->GetHierarchyChildLink()->GetIndex()).first;
            parent->addChild(child);
            addedlinks.at((*itjoint)->GetHierarchyChildLink()->GetIndex()) = 1;
        }
        else {
            // already set, cannot set twice...
        }
    }

    // have to add the left over links to the root group
    for(size_t ilink = 0; ilink < addedlinks.size(); ++ilink) {
        if( addedlinks[ilink] == 0 ) {
            _osgdata->addChild(_veclinks.at(ilink).first);
        }
    }

    // Geometries only use a handful of distinct materials across the whole scene.
    // Sharing identical state sets lets cull group them into one state graph and lets draw skip redundant state changes.
    osgDB::SharedStateManager* pSharedStateManager = osgDB::Registry::instance()->getOrCreateSharedStateManager();
    pSharedStateManager->prune(); // drop state sets that only the manager still holds, e.g. from reloaded or removed bodies
    pSharedStateManager->share(_osgdata.get());

    _bReload = false;
    _bDrawStateChanged = false;
}

void KinBodyItem::_PrintMatrix(osg::Matrix& m)
{
    for (size_t i = 0; i < 4; i++) {
        RAVELOG_INFO("Line '%d'= %f %f %f %f\n",i,m(i,0),m(i,1),m(i,2),m(i,3));
    }
}

void KinBodyItem::_PrintSceneGraph(const std::string& currLevel, OSGNodePtr currNode)
{
    std::string level;
    level = currLevel;

    // check to see if we have a valid (non-NULL) node.
    // if we do have a null node, return NULL.
    if ( !!currNode) {
        level = level + "-";
        RAVELOG_INFO_FORMAT("|%sNode class:%s (%s)\n",currLevel%currNode->className()%currNode->getName());
        OSGGroupPtr currGroup = currNode->asGroup(); // returns NULL if not a group.
        if ( !!currGroup ) {
            for (unsigned int i = 0; i < currGroup->getNumChildren(); i++) {
                _PrintSceneGraph(level,currGroup->getChild(i));
            }
        }
    }
}

void KinBodyItem::_PrintNodeFeatures(OSGNodePtr node)
{
//  RAVELOG_VERBOSE("----->>>> printNodeFeatures(node)\n");
//  osg::StateSet* state;
//  osg::Material* mat;
//  osg::Light  *light;
//  osg::Geode  *geode;


//  for (size_t i = 0; i < node->asGroup()->getNumChildren(); i++)
//  {
//    geode = node->asGroup()->getChild(i)->asGroup()->getChild(0)->asGeode();
//    state = geode->getDrawable(0)->getOrCreateStateSet();
//    RAVELOG_VERBOSE("Number of Attributes = %d\n",state->getAttributeList().size());
//    RAVELOG_VERBOSE("Number of Modes = %d\n",state->getModeList().size());

//    mat = (osg::Material*)state->getAttribute(osg::StateAttribute::MATERIAL);
//    if (!!mat)
//    {
//      RAVELOG_INFO("SHININESS= %f\n",mat->getShininess(osg::Material::FRONT));
//      RAVELOG_INFO("Color Mode = %d\n",mat->getColorMode());
//    }
//    if (!!state)
//    {
//      RAVELOG_DEBUG("GEODE has StateSet\n");
//      for (osg::StateSet::AttributeList::iterator it = state->getAttributeList().begin();
//          it != state->getAttributeList().end();
//          it++)
//      {
//        RAVELOG_VERBOSE("Attribute Type: %d\n",(*it).first.first);
//      }
//      for (osg::StateSet::ModeList::iterator it = state->getModeList().begin();
//          it != state->getModeList().end();
//          it++)
//      {
//
//      }
//    }
//    else
//    {
//      RAVELOG_DEBUG("GEODE does NOT have StateSet\n");
//    }
//  }
}

/// Generate normals
//osg::ref_ptr<osg::Vec3Array> KinBodyItem::_GenerateNormals(const TriMesh& trimesh)
//{
//    osg::ref_ptr<osg::Vec3Array> normals(new osg::Vec3Array());
//    normals->reserveArray(trimesh.indices.size()/3);
//    unsigned int fi = 0;
//    while (fi+2 < trimesh.indices.size() ) {
//        // Edge vectors
//        Vector v0 = trimesh.vertices.at(trimesh.indices[fi]);
//        Vector v1 = trimesh.vertices.at(trimesh.indices[fi+1]);
//        Vector v2 = trimesh.vertices.at(trimesh.indices[fi+2]);
//
//        Vector e0 = v1 - v0;
//        Vector e1 = v2 - v0;
//
//        // Cross-product of e0,e1
//        Vector vn = e0.cross(e1);
//        vn.normalize3();
//        // Add to per-face normals
//        normals->push_back(osg::Vec3(vn.x,vn.y,vn.z));
//        fi+=3;
//    }
//
//    return normals;
//}

void KinBodyItem::_AddSafetyGeometryOverlay(const KinBody::LinkPtr& porlink, OSGMatrixTransformPtr posglinktrans)
{
    const KinBody::LinkInfo& linkinfo = porlink->GetInfo();
    if( linkinfo._mapExtraGeometriesSafety.empty() ) {
        return;
    }

    // The safety overlay is fully independent of the standard geometry visibility: each safety geometry
    // renders if and only if its own _bVisible flag is set, so e.g. the safety
    // envelope can be inspected alone while the standard geometry is hidden.

    // One group per link holds all of this link's safety geometries, mainly for scene-graph clarity.
    OSGGroupPtr posglinksafety = new osg::Group();
    posglinksafety->setName(str(boost::format("link%dsafety")%porlink->GetIndex()));

    // Mujin primary orange (#e76125), rendered translucent so the real geometry stays visible underneath.
    const osg::Vec4f safetyColor(0.905f, 0.380f, 0.145f, 1.0f);
    const float safetyTransparency = 0.65f;

    FOREACHC(itgroup, linkinfo._mapExtraGeometriesSafety) {
        FOREACHC(itinfo, itgroup->second) {
            const KinBody::GeometryInfoPtr& pinfo = *itinfo;
            if( !pinfo ) {
                continue;
            }
            // Visibility is driven purely by the per-geometry flag, mirroring the active path.
            if( !pinfo->_bVisible ) {
                continue;
            }
            // if( !pinfo->_bVisible && _viewmode == VG_RenderOnly ) {
            //     continue;
            // }
            // Render every safety geometry uniformly from its collision mesh, regardless of primitive
            // type. Generate the mesh on demand if it has not been computed yet.
            if( pinfo->_meshcollision.vertices.empty() ) {
                pinfo->InitCollisionMesh();
            }
            const TriMesh& mesh = pinfo->_meshcollision;
            if( mesh.indices.empty() ) {
                continue;
            }

            osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;
            osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array();
            vertices->reserveArray(mesh.vertices.size());
            for(size_t i = 0; i < mesh.vertices.size(); ++i) {
                const RaveVector<float> v = mesh.vertices[i];
                vertices->push_back(osg::Vec3(v.x, v.y, v.z));
            }
            geom->setVertexArray(vertices.get());

            osg::DrawElementsUInt* prim = new osg::DrawElementsUInt(osg::PrimitiveSet::TRIANGLES, mesh.indices.size());
            for(size_t i = 0; i < mesh.indices.size(); ++i) {
                (*prim)[i] = mesh.indices[i];
            }
            geom->addPrimitiveSet(prim);
            geom->setUseVertexBufferObjects(true);
            osgUtil::SmoothingVisitor::smooth(*geom);

            osg::ref_ptr<osg::Geode> geode = new osg::Geode;
            geode->addDrawable(geom);

            // geometry-local transform (relative to the link), named for scene-graph introspection
            OSGMatrixTransformPtr pgeomtrans = new osg::MatrixTransform();
            pgeomtrans->setName(str(boost::format("%s/%s")%itgroup->first%pinfo->_name));
            SetMatrixTransform(*pgeomtrans, pinfo->GetTransform());
            pgeomtrans->addChild(geode);

            // translucent material + transparent-bin setup (mirrors the active-geometry path)
            osg::ref_ptr<osg::StateSet> state = pgeomtrans->getOrCreateStateSet();
            osg::ref_ptr<osg::Material> mat = new osg::Material;
            mat->setDiffuse(osg::Material::FRONT_AND_BACK, safetyColor);
            mat->setAmbient(osg::Material::FRONT_AND_BACK, safetyColor);
            mat->setEmission(osg::Material::FRONT, osg::Vec4(0.0, 0.0, 0.0, 1.0));
            mat->setTransparency(osg::Material::FRONT_AND_BACK, safetyTransparency);
            state->setAttributeAndModes(mat, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
            state->setAttributeAndModes(new osg::BlendFunc(osg::BlendFunc::SRC_ALPHA, osg::BlendFunc::ONE_MINUS_SRC_ALPHA));
            state->setMode(GL_BLEND, osg::StateAttribute::ON);
            state->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
            osg::Depth* depth = new osg::Depth;
            depth->setWriteMask(false); // do not occlude the real geometry behind it
            state->setAttributeAndModes(depth, osg::StateAttribute::ON);

            posglinksafety->addChild(pgeomtrans);
        }
    }

    if( posglinksafety->getNumChildren() > 0 ) {
        posglinktrans->addChild(posglinksafety);
    }
}

void KinBodyItem::GetRenderedSafetyGeometryNames(std::vector<std::pair<int, std::string> >& vnames) const
{
    vnames.clear();
    for(size_t ilink = 0; ilink < _veclinks.size(); ++ilink) {
        OSGMatrixTransformPtr posglinktrans = _veclinks[ilink].second;
        if( !posglinktrans ) {
            continue;
        }
        const std::string safetygroupname = str(boost::format("link%dsafety")%ilink);
        for(unsigned int ichild = 0; ichild < posglinktrans->getNumChildren(); ++ichild) {
            osg::Node* pchild = posglinktrans->getChild(ichild);
            if( !pchild || pchild->getName() != safetygroupname ) {
                continue;
            }
            osg::Group* pgroup = pchild->asGroup();
            if( !pgroup ) {
                continue;
            }
            for(unsigned int igeom = 0; igeom < pgroup->getNumChildren(); ++igeom) {
                vnames.push_back(std::make_pair((int)ilink, pgroup->getChild(igeom)->getName()));
            }
        }
    }
}

void KinBodyItem::_HandleGeometryChangedCallback()
{
    _bReload = true;
}

void KinBodyItem::_HandleDrawChangedCallback()
{
    _bDrawStateChanged = true;
}

bool KinBodyItem::UpdateFromOSG()
{
    if( !_pbody ) {
        return false;
    }
    vector<Transform> vtrans(_veclinks.size());

    WorldCoordOfNodeVisitor visitor(_osgSceneRoot);
    _osgWorldTransform->accept(visitor);
    if( !visitor.IsDone() ) {
        RAVELOG_WARN_FORMAT("node %s might not be attached to the viewer root", _name);
        return false;
    }

    Transform tglob = GetRaveTransformFromMatrix(visitor.wcMatrix);
    WorldCoordOfNodeVisitor linkvisitor(_osgdata);

    // need to use the WorldCoordOfNodeVisitor for getting the link transforms with respect to _osgWorldTransform since there could be draggers in between
    for(size_t ilink = 0; ilink < vtrans.size(); ++ilink) {
        linkvisitor.Reset();
        _veclinks.at(ilink).second->accept(linkvisitor);
        if( linkvisitor.IsDone() ) {
            vtrans[ilink] = tglob * GetRaveTransformFromMatrix(linkvisitor.wcMatrix);
        }
        else {
            Transform tlinkrel = GetRaveTransform(*_veclinks.at(ilink).second);
            vtrans[ilink] = tglob * tlinkrel;
        }
    }

    boost::shared_ptr<EnvironmentLock> lockenv = LockEnvironmentWithTimeout(_pbody->GetEnv(), 50000);
    if( !!lockenv ) {
        _pbody->SetLinkTransformations(vtrans,_vjointvalues);
        _pbody->GetLinkTransformations(_vtrans,_vjointvalues);
    }
    else {
        RAVELOG_WARN("failed to acquire environment lock for updating body (viewer updates might be choppy, otherwise this does not affect internal openrave state)\n");
    }
    return true;
}

void KinBodyItem::GetDOFValues(vector<dReal>& vjoints) const
{
    std::lock_guard<std::mutex> lock(_mutexjoints);
    vjoints = _vjointvalues;
}

void KinBodyItem::GetLinkTransformations(vector<Transform>& vtrans, std::vector<dReal>& vdofvalues) const
{
    std::lock_guard<std::mutex> lock(_mutexjoints);
    vtrans = _vtrans;
    vdofvalues = _vjointvalues;
}

bool KinBodyItem::UpdateFromModel()
{
    if( !_pbody ) {
        return false;
    }
    vector<Transform> vtrans;
    vector<dReal> vjointvalues;

    {
        boost::shared_ptr<EnvironmentLock> lockenv = LockEnvironmentWithTimeout(_pbody->GetEnv(), 50000);
        if( !lockenv ) {
            return false;
        }
        if( _bReload || _bDrawStateChanged ) {
            Load();
        }
        else {
            _osgdata->setName(_pbody->GetName());
        }

        // make sure the body is still present!
        if( _pbody->GetEnv()->GetBodyFromEnvironmentBodyIndex(_environmentid) == _pbody ) {
            _pbody->GetLinkTransformations(_vtrans, _vjointvalues);
            _pbody->GetDOFValues(vjointvalues);
        }
        else {
            _pbody.reset();
        }
    }

    return UpdateFromModel(vjointvalues,vtrans);
}

bool KinBodyItem::UpdateFromModel(const vector<dReal>& vjointvalues, const vector<Transform>& vtrans)
{
    OSGMatrixTransformPtr mtransform;
    if(!_pbody ) {
        // don't update, physics is disabled anyway
        return false;
    }

    if( _bReload || _bDrawStateChanged ) {
        EnvironmentLock lockenv(_pbody->GetEnv()->GetMutex());
        if( !!lockenv ) {
            if( _bReload || _bDrawStateChanged ) {
                Load();
                _bSceneGraphModified = true;
            }
        }
    }

    std::lock_guard<std::mutex> lock(_mutexjoints);

    const bool bIsDefaultHierarchy = _IsDefaultHierarchy();
    _vjointvalues = vjointvalues;
    _vtrans = vtrans;
    _bLastUpdateUsedDefaultHierarchy = false;

    if( _vtrans.size() == 0 || _veclinks.size() != _vtrans.size() ) {
        // something's wrong, so just return
        return false;
    }

    // Global transform
    Transform tglob = _vtrans.at(0); //_pbody->GetCenterOfMass();

    // _osgWorldTransform might not be rooted at the world frame directly, so have to first set it to the identity and then take its world offset
    osg::Matrixd ident; ident.makeIdentity();
    _osgWorldTransform->setMatrix(ident);

    WorldCoordOfNodeVisitor visitor(_osgSceneRoot);
    _osgWorldTransform->accept(visitor);
    if( !visitor.IsDone() ) {
        visitor.wcMatrix.makeIdentity();
    }

    Transform tworldoffset = GetRaveTransformFromMatrix(visitor.wcMatrix);
    SetMatrixTransform(*_osgWorldTransform, tworldoffset.inverse() * tglob);

    //  Link iterator
    WorldCoordOfNodeVisitor linkvisitor(_osgdata);

    for(size_t ilink = 0; ilink < _veclinks.size(); ++ilink) {
        linkvisitor.Reset();
        _veclinks.at(ilink).first->accept(linkvisitor);
        Transform tlocal;
        if( linkvisitor.IsDone() ) {
            // have to do this since there can be draggers affecting _veclinks.at(ilink).first
            tlocal = GetRaveTransformFromMatrix(linkvisitor.wcMatrix).inverse() * tglob.inverse() * _vtrans.at(ilink);
        }
        else {
            tlocal = tglob.inverse() * _vtrans.at(ilink);
        }
        SetMatrixTransform(*_veclinks.at(ilink).second, tlocal);
    }

    _bSceneGraphModified = true;
    _bLastUpdateUsedDefaultHierarchy = bIsDefaultHierarchy;
    return true;
}

bool KinBodyItem::_IsDefaultHierarchy() const
{
    // Draggers are inserted as a MatrixTransform parent of either the body root or a link's group node.
    if (_osgWorldTransform->getNumParents() != 1 || _osgWorldTransform->getParent(0) != _osgSceneRoot.get()) {
        return false;
    }
    for (const LinkNodes& linkNodes : _veclinks) {
        for (unsigned int iparent = 0; iparent < linkNodes.first->getNumParents(); ++iparent) {
            if (!!linkNodes.first->getParent(iparent)->asTransform()) {
                return false;
            }
        }
    }
    return true;
}


void KinBodyItem::SetCropContainerMarginsVisible(const std::string& linkName, const std::string& geometryName, const std::string& cropContainerMarginsType, bool visible)
{
    std::pair<std::string, std::string> linkGeometryNames(linkName, geometryName);
    if (cropContainerMarginsType == "cropContainerMargins") {
        if (visible) {
            _visibleCropContainerMargins.insert(linkGeometryNames);
        } else {
            _visibleCropContainerMargins.erase(linkGeometryNames);
            _cropContainerMarginsLabel = nullptr;
        }
        Load();
    }
    else if (cropContainerMarginsType == "cropContainerEmptyMargins") {
        if (visible) {
            _visibleCropContainerEmptyMargins.insert(linkGeometryNames);
        } else {
            _visibleCropContainerEmptyMargins.erase(linkGeometryNames);
            _cropContainerEmptyMarginsLabel = nullptr;
        }
        Load();
    }
}

void KinBodyItem::SetGrab(bool bGrab, bool bUpdate)
{
    if(!_pbody ) {
        return;
    }

    bGrabbed = bGrab;
    if( bGrab ) {
        SetVisualizationMode("selected");
    }
    else {
        SetVisualizationMode("");
    }

    if( bUpdate ) {
        if( bGrab ) {
            UpdateFromModel();
        }
        else {
            UpdateFromOSG();
        }
    }
}

KinBody::LinkPtr KinBodyItem::GetLinkFromOSG(OSGNodePtr plinknode) const
{
    FindNode search(plinknode);
    for(size_t ilink = 0; ilink < _veclinks.size(); ++ilink) {
        search.apply(*_veclinks[ilink].second);
        if( search.IsFound() ) {
            return _pbody->GetLinks().at(ilink);
        }
    }

    return KinBody::LinkPtr();
}

KinBody::Link::GeometryPtr KinBodyItem::GetGeomFromOSG(OSGNodePtr pgeomnode) const
{
    FindNode search(pgeomnode);
    for(size_t ilink = 0; ilink < _vecgeoms.size(); ++ilink) {
        for(size_t igeom = 0; igeom < _vecgeoms.at(ilink).size(); ++igeom) {
            search.apply(*_vecgeoms[ilink][igeom].second);
            if( search.IsFound() ) {
                return _pbody->GetLinks().at(ilink)->GetGeometries().at(igeom);
            }
        }
    }

    return KinBody::Link::GeometryPtr();
}

RobotItem::RobotItem(OSGGroupPtr osgSceneRoot, OSGGroupPtr osgFigureRoot, RobotBasePtr robot, ViewGeometry viewgeom) : KinBodyItem(osgSceneRoot, osgFigureRoot, robot, viewgeom)
{
    _probot = robot;
}

RobotItem::~RobotItem()
{
    if( !!_osgFigureRoot ) {
        FOREACH(it, _vEndEffectors) {
            _osgFigureRoot->removeChild(it->_pswitch);
        }
        FOREACH(it, _vAttachedSensors) {
            _osgFigureRoot->removeChild(it->_pswitch);
        }
    }
}

void RobotItem::SetGrab(bool bGrab, bool bUpdate)
{
    if( !_probot ) {
        return;
    }
//    if( bGrab ) {
//        // turn off any controller commands if a robot..?
//        if( !!_probot->GetController() ) {
//            _probot->GetController()->SetPath(TrajectoryBaseConstPtr());
//        }
//    }

    FOREACH(itee, _vEndEffectors) {
        if( bGrab ) {
            itee->_pswitch->setAllChildrenOn();
        }
        else {
            itee->_pswitch->setAllChildrenOff();
        }
    }
    FOREACH(itee, _vAttachedSensors) {
        if( bGrab ) {
            itee->_pswitch->setAllChildrenOn();
        }
        else {
            itee->_pswitch->setAllChildrenOff();
        }
    }

    KinBodyItem::SetGrab(bGrab, bUpdate);
}

void RobotItem::Load()
{
    KinBodyItem::Load();
    if( !!_osgFigureRoot ) {
        FOREACH(it, _vEndEffectors) {
            _osgFigureRoot->removeChild(it->_pswitch);
        }
        FOREACH(it, _vAttachedSensors) {
            _osgFigureRoot->removeChild(it->_pswitch);
        }
    }
    _vEndEffectors.resize(0);
    _vAttachedSensors.resize(0);

    FOREACHC(itmanip, _probot->GetManipulators()) {
        if(!!(*itmanip)->GetEndEffector()) {
            OSGSwitchPtr peeswitch = new osg::Switch();
            OSGGroupPtr peesep = new osg::Group();
            OSGMatrixTransformPtr ptrans = new osg::MatrixTransform();
            _vEndEffectors.push_back(EE(ptrans, peeswitch));
            _vEndEffectors.back().manip = *itmanip;

            if( !!_osgFigureRoot ) {
                _osgFigureRoot->addChild(peeswitch);
            }
            peeswitch->addChild(ptrans);
            peeswitch->setAllChildrenOff();
            ptrans->addChild(peesep);
            SetMatrixTransform(*ptrans, (*itmanip)->GetTransform());

            peesep->addChild(CreateOSGXYZAxes(0.1, 0.0005));

            // add text
            osg::ref_ptr<OSGLODLabel> labelTrans = new OSGLODLabel((*itmanip)->GetName());
            peesep->addChild(labelTrans);
        }
    }

    FOREACHC(itattsensor, _probot->GetAttachedSensors()) {
        if(!!(*itattsensor)->GetAttachingLink()) {
            OSGSwitchPtr peeswitch = new osg::Switch();
            OSGGroupPtr peesep = new osg::Group();
            OSGMatrixTransformPtr ptrans = new osg::MatrixTransform();
            _vAttachedSensors.push_back(EE(ptrans, peeswitch));
            _vAttachedSensors.back().attsensor = *itattsensor;

            if( !!_osgFigureRoot ) {
                _osgFigureRoot->addChild(peeswitch);
            }
            peeswitch->addChild(ptrans);
            peeswitch->setAllChildrenOff();
            ptrans->addChild(peesep);
            SetMatrixTransform(*ptrans, (*itattsensor)->GetTransform());

            peesep->addChild(CreateOSGXYZAxes(0.1, 0.0005));

            // Add Text
            {
                OSGGroupPtr ptextsep = new osg::Group();
                osg::ref_ptr<osg::Geode> textGeode = new osg::Geode;
                peesep->addChild(ptextsep);

                osg::Matrix matrix;
                OSGMatrixTransformPtr ptransform = new osg::MatrixTransform();
                ptransform->setReferenceFrame(osg::Transform::RELATIVE_RF);
                matrix.setTrans(osg::Vec3f(0, 0, 0));//.02f,0.02f,0.02f));
                ptextsep->addChild(ptransform);

                osg::ref_ptr<osgText::Text> text = new osgText::Text();

                //Set the screen alignment - always face the screen
                text->setAxisAlignment(osgText::Text::SCREEN);
                text->setCharacterSizeMode(osgText::Text::SCREEN_COORDS);
                text->setCharacterSize(50.0);

                text->setColor(osg::Vec4(0,0,0,1));
                text->setEnableDepthWrites(false);

                text->setBackdropType(osgText::Text::DROP_SHADOW_BOTTOM_RIGHT);
                text->setBackdropColor(osg::Vec4(1,1,1,1));


                text->getOrCreateStateSet()->setMode(GL_DEPTH_TEST,osg::StateAttribute::OFF);
                //text->setFontResolution(18,18);

                text->setText((*itattsensor)->GetName());//str(boost::format("EE%d")%index));
                textGeode->addDrawable(text);
                ptextsep->addChild(textGeode);
            }
        }
    }
}

bool RobotItem::UpdateFromOSG()
{
    if( !KinBodyItem::UpdateFromOSG() ) {
        return false;
    }
    return true;
}

bool RobotItem::UpdateFromModel(const vector<dReal>& vjointvalues, const vector<Transform>& vtrans)
{
    if( !KinBodyItem::UpdateFromModel(vjointvalues,vtrans) ) {
        return false;
    }
    if( bGrabbed ) {
        _bSceneGraphModified = true;
        // only updated when grabbing!
        //RaveTransform<float> transInvRoot = GetRaveTransform(*_osgWorldTransform).inverse();

        FOREACH(itee, _vEndEffectors) {
            RobotBase::ManipulatorConstPtr manip = itee->manip.lock();//_probot->GetManipulators().at(itee->_index);
            if( !!manip ) {
                //RaveTransform<float> tgrasp = vtrans.at(manip->GetEndEffector()->GetIndex())*manip->GetLocalToolTransform();
                SetMatrixTransform(*itee->_ptrans, manip->GetTransform());//transInvRoot * tgrasp);
            }
        }

        FOREACH(itee, _vAttachedSensors) {
            RobotBase::AttachedSensorConstPtr sensor = itee->attsensor.lock();//_probot->GetAttachedSensors().at(itee->_index);
            if( !!sensor->GetAttachingLink() ) {
                //RaveTransform<float> tgrasp = vtrans.at(sensor->GetAttachingLink()->GetIndex())*sensor->GetRelativeTransform();
                SetMatrixTransform(*itee->_ptrans, sensor->GetTransform());//transInvRoot * tgrasp);
            }
        }
    }

    return true;
}

void DrawCropContainerMargins(OSGGroupPtr pgeometrydata, const float zOffset, const Vector& innerExtents, const Vector& negativeCropContainerMargins, const Vector& positiveCropContainerMargins, const RaveVector<float>& color, float transparency){
    if(negativeCropContainerMargins == Vector(0, 0, 0) && positiveCropContainerMargins == Vector(0, 0, 0)){
        // do nothing if CropContainerMargins are all zeros
        return;
    }

    osg::ref_ptr<osg::Box> box = new osg::Box();
    box->setCenter(osg::Vec3f(
        (negativeCropContainerMargins.x - positiveCropContainerMargins.x) * 0.5,
        (negativeCropContainerMargins.y - positiveCropContainerMargins.y) * 0.5,
        // The z = 0 plane sits at the bottom of the outer extent.
        // First, move up by zOffset to reach the bottom of inner extent.
        // Then move up by (innerExtents.z / 2) to reach the center of the box.
        (negativeCropContainerMargins.z - positiveCropContainerMargins.z) * 0.5 + innerExtents.z * 0.5 + zOffset
    ));
    box->setHalfLengths(osg::Vec3f(
        (innerExtents.x - negativeCropContainerMargins.x - positiveCropContainerMargins.x) * 0.5,
        (innerExtents.y - negativeCropContainerMargins.y - positiveCropContainerMargins.y) * 0.5,
        (innerExtents.z - negativeCropContainerMargins.z - positiveCropContainerMargins.z) * 0.5
    ));

    osg::Geode *boxGeode = new osg::Geode;
    osg::ref_ptr<osg::ShapeDrawable> shapeDrawable = new osg::ShapeDrawable(box.get());
    boxGeode->addDrawable(shapeDrawable.get());

    // setup color and transparency
    osg::ref_ptr<osg::Material> boxMaterial = new osg::Material;
    boxMaterial->setDiffuse(osg::Material::FRONT_AND_BACK, osg::Vec4(color.x, color.y, color.z, 1));
    boxMaterial->setTransparency(osg::Material::FRONT_AND_BACK, transparency);
    boxGeode->getOrCreateStateSet()->setAttributeAndModes(boxMaterial, osg::StateAttribute::PROTECTED);
    boxGeode->getOrCreateStateSet()->setAttributeAndModes(new osg::BlendFunc(osg::BlendFunc::SRC_ALPHA, osg::BlendFunc::ONE_MINUS_SRC_ALPHA ));

    // Enable blending, select transparent bin.
    boxGeode->getOrCreateStateSet()->setMode( GL_BLEND, osg::StateAttribute::ON );
    boxGeode->getOrCreateStateSet()->setRenderingHint( osg::StateSet::TRANSPARENT_BIN );

    // Enable depth test so that an opaque polygon will occlude a transparent one behind it.
    boxGeode->getOrCreateStateSet()->setMode( GL_DEPTH_TEST, osg::StateAttribute::ON );

    // Conversely, disable writing to depth buffer so that
    // a transparent polygon will allow polygons behind it to shine thru.
    // OSG renders transparent polygons after opaque ones.
    osg::Depth* depth = new osg::Depth;
    depth->setWriteMask( false );
    boxGeode->getOrCreateStateSet()->setAttributeAndModes( depth, osg::StateAttribute::ON );

    // Disable conflicting modes.
    boxGeode->getOrCreateStateSet()->setMode( GL_LIGHTING, osg::StateAttribute::OFF );

    pgeometrydata->addChild(boxGeode);
}

}
