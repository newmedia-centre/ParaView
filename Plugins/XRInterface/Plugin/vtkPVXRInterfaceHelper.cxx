// SPDX-FileCopyrightText: Copyright (c) Kitware Inc.
// SPDX-License-Identifier: BSD-3-Clause
#include "vtkPVXRInterfaceHelper.h"

#if XRINTERFACE_HAS_OPENVR_SUPPORT
// must be before others due to glew include
#include "vtkOpenVRRenderWindow.h"
#include "vtkOpenVRRenderWindowInteractor.h"
#include "vtkOpenVRRenderer.h"
#endif

#if XRINTERFACE_HAS_OPENXR_SUPPORT
#include "vtkOpenXRManagerConnection.h"
#include "vtkOpenXRRenderWindow.h"
#include "vtkOpenXRRenderWindowInteractor.h"
#include "vtkOpenXRRenderer.h"
#endif

#if XRINTERFACE_HAS_OPENXRREMOTING_SUPPORT
#include "vtkOpenXRManagerRemoteConnection.h"
#include "vtkOpenXRRemotingRenderWindow.h"
#include "vtkWin32OpenGLDXRenderWindow.h"
#endif

#include "vtkVRRenderWindow.h"

#include "QVTKOpenGLWindow.h"
#include "pqActiveObjects.h"
#include "pqApplicationCore.h"
#include "pqCoreUtilities.h"
#include "pqMainWindowEventManager.h"
#include "pqPipelineSource.h"
#include "pqServerManagerModel.h"
#include "pqXRInterfaceControls.h"
#include "vtkActor.h"
#include "vtkAssemblyPath.h"
#include "vtkBoundingBox.h"
#include "vtkCallbackCommand.h"
#include "vtkCellPicker.h"
#include "vtkCullerCollection.h"
#include "vtkDisplaySizedImplicitPlaneRepresentation.h"
#include "vtkEventData.h"
#include "vtkGenericOpenGLRenderWindow.h"
#include "vtkImageData.h"
#include "vtkImplicitPlaneRepresentation.h"
#include "vtkInformation.h"
#include "vtkLight.h"
#include "vtkLightCollection.h"
#include "vtkMath.h"
#include "vtkMatrix4x4.h"
#include "vtkMatrixToLinearTransform.h"
#include "vtkObjectFactory.h"
#include "vtkOpenGLFramebufferObject.h"
#include "vtkOpenGLPolyDataMapper.h"
#include "vtkOpenGLQuadHelper.h"
#include "vtkOpenGLShaderCache.h"
#include "vtkOpenGLState.h"
#include "vtkPVRenderView.h"
#include "vtkPVXMLElement.h"
#include "vtkPVXRInterfaceCollaborationClient.h"
#include "vtkPVXRInterfaceExporter.h"
#include "vtkPVXRInterfacePluginLocation.h"
#include "vtkPVXRInterfaceWidgets.h"
#include "vtkPlaneSource.h"
#include "vtkPolyDataMapper.h"
#include "vtkProp3D.h"
#include "vtkPropCollection.h"
#include "vtkProperty.h"
#include "vtkQWidgetRepresentation.h"
#include "vtkQWidgetTexture.h"
#include "vtkQWidgetWidget.h"
#include "vtkRenderViewBase.h"
#include "vtkRendererCollection.h"
#include "vtkSMProperty.h"
#include "vtkSMPropertyHelper.h"
#include "vtkSMProxyLocator.h"
#include "vtkSMRepresentedArrayListDomain.h"
#include "vtkSMSession.h"
#include "vtkSMSessionProxyManager.h"
#include "vtkSMSourceProxy.h"
#include "vtkSMViewProxy.h"
#include "vtkShaderProgram.h"
#include "vtkShaderProperty.h"
#include "vtkSphereSource.h"
#include "vtkStringArray.h"
#include "vtkStringFormatter.h"
#include "vtkTexture.h"
#include "vtkTimerLog.h"
#include "vtkTransform.h"
#include "vtkVRFollower.h"
#include "vtkVRInteractorStyle.h"
#include "vtkVRModel.h"
#include "vtkVRRay.h"
#include "vtkVRRenderWindowInteractor.h"
#include "vtkVRRenderer.h"
#include "vtkVector.h"
#include "vtkWeakPointer.h"
#include "vtkXMLDataElement.h"
#include "vtkXRInterfacePolyfill.h"
#include "vtksys/FStream.hxx"
#include "vtksys/SystemTools.hxx"
#include <QCoreApplication>
#include <QModelIndex>
#include <QPointF>
#include <QPointer>
#include <QSlider>
#include <QStyle>
#include <QStyleOptionSlider>
#include <QWidget>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <sstream>
#include <thread>

struct vtkPVXRInterfaceHelper::vtkInternals
{
  /*
   * Event handler which responds to navigation events by sending updated
   * avatar torso up vector message to collaborators.
   */
  class vtkNavigationObserver : public vtkCommand
  {
  public:
    static vtkNavigationObserver* New() { return new vtkNavigationObserver; }

    void Execute(
      vtkObject* caller, unsigned long vtkNotUsed(event), void* vtkNotUsed(calldata)) override
    {
      vtkRenderWindow* renwin = vtkRenderWindow::SafeDownCast(caller);
      if (renwin)
      {
        if (this->CollabClient != nullptr)
        {
          renwin->GetPhysicalToWorldMatrix(this->NavigationMatrix.Get());
          this->CollabClient->GetAvatarInitialUpVector(this->avatarUp);
          this->NavigationMatrix->MultiplyPoint(this->avatarUp, this->avatarUp);
          this->CollabClient->SendAvatarUpVector(this->avatarUp);
        }
      }
    }

    vtkPVXRInterfaceCollaborationClient* CollabClient;

  protected:
    vtkNavigationObserver()
      : CollabClient(nullptr)
    {
    }
    ~vtkNavigationObserver() override = default;

  private:
    vtkNew<vtkMatrix4x4> NavigationMatrix;
    double avatarUp[4];
  };

  vtkNew<vtkNavigationObserver> NavigationObserver;
  vtkNew<vtkQWidgetWidget> QWidgetWidget;
  vtkPVRenderView* View = nullptr;
  vtkSmartPointer<vtkOpenGLRenderWindow> RenderWindow;
  vtkSmartPointer<vtkRenderWindowInteractor> Interactor;
  vtkTimeStamp PropUpdateTime;
  bool Done = false;
  std::vector<vtkVRCamera::Pose> SavedCameraPoses;
  std::size_t LastCameraPoseIndex = 0;
  std::vector<vtkPVXRInterfaceHelperLocation> Locations;
  int LoadLocationValue = -1;
  QVTKOpenGLWindow* ObserverWidget = nullptr;
  vtkNew<vtkOpenGLCamera> ObserverCamera;
  vtkNew<vtkPVXRInterfaceExporter> Exporter;

  // To simulate dpad with a trackpad on OpenXR we need to
  // store the last position
  double LeftTrackPadPosition[2] = { 0., 0. };

  // Spherical camera orbit state. Anchored at orbit start so both the data
  // and world-anchored floor stay fixed while the user's POV orbits.
  struct OrbitState
  {
    bool Active = false;
    vtkEventDataDevice Device = vtkEventDataDevice::Unknown;
    double WorldPivot[3] = { 0.0, 0.0, 0.0 };
    double WorldUp[3] = { 0.0, 1.0, 0.0 };
    double BaseViewDir[3] = { 0.0, 0.0, -1.0 };    // horizontal unit vector in world
    double BaseHorizRadial[3] = { 0.0, 0.0, 1.0 }; // horizontal unit vector pivot -> head
    double BaseHeadPhysical[3] = { 0.0, 0.0, 0.0 };
    double BaseDirection[3] = { 0.0, 0.0, -1.0 };  // controller ray, physical coordinates
    double BaseElevation = 0.0;                    // radians
    double Radius = 1.0;                           // world units
    double BaseScale = 1.0;
    double StickY = 0.0;
    double LastUpdateTime = 0.0;
  };
  OrbitState Orbit;

  struct FlyState
  {
    bool Active = false;
    vtkEventDataDevice Device = vtkEventDataDevice::Unknown;
    double Stick[2] = { 0.0, 0.0 };
    double ElevationStick = 0.0;
    double LastUpdateTime = 0.0;
  };
  FlyState Fly;
  double HeadsetWorldDirection[3] = { 0.0, 0.0, -1.0 };
  bool HasHeadsetDirection = false;

  struct PropGrabState
  {
    bool Active = false;
    bool IsRayGrab = false;
    vtkWeakPointer<vtkProp3D> Prop;
    double AnchorDistance = 0.0;
    double AnchorYawRadians = 0.0;
    double Stick[2] = { 0.0, 0.0 };
    double LastAnchorTime = 0.0;
    double LastWorldPosition[3] = { 0.0, 0.0, 0.0 };
    double LastWorldDirection[3] = { 0.0, 0.0, -1.0 };
    double LastWorldOrientation[4] = { 0.0, 0.0, 0.0, 1.0 };
    vtkNew<vtkMatrix4x4> BasePropToAttach; // T_a0^-1 * M_0
  };
  std::array<PropGrabState, vtkEventDataNumberOfDevices> PropGrabs;

  vtkSmartPointer<vtkActor> WorldFloorActor;
  bool ShowFloor = true;

  vtkSmartPointer<vtkActor> OrbitPivotActor;
  vtkSmartPointer<vtkSphereSource> OrbitPivotSphere;

  struct SliderDragState
  {
    bool Active = false;
    vtkEventDataDevice Device = vtkEventDataDevice::Unknown;
    QPointer<QSlider> Slider;
  };
  SliderDragState SliderDrag;

  // Snap turn must return to center before turning again
  bool SnapTurnLatched[vtkEventDataNumberOfDevices] = {};

  vtkPVXRInterfaceHelper::SurfacePickCallback PendingSurfacePick;
};

namespace
{
// Orbit rotation applied for one radian of controller ray rotation.
constexpr double OrbitGain = 2.0;
// Fraction of the distance to the pivot covered per second at full stick.
constexpr double OrbitDollySpeed = 1.5;
// Closest distance to the pivot reachable with dolly, in meters (multiplied by scale).
constexpr double OrbitMinimumDistance = 0.1;
constexpr double SnapTurnAngle = 30.0;

double ApplyDeadZone(double value)
{
  constexpr double deadZone = 0.15;
  const double magnitude = std::clamp((std::abs(value) - deadZone) / (1.0 - deadZone), 0.0, 1.0);
  return std::copysign(magnitude, value);
}

double ScalePickToleranceForClippingRange(vtkRenderer* renderer, double baseTolerance)
{
  if (!renderer || !renderer->GetActiveCamera())
  {
    return baseTolerance;
  }
  double physicalScale = 1.0;
  if (auto* rw = vtkVRRenderWindow::SafeDownCast(renderer->GetVTKWindow()))
  {
    if (rw->GetPhysicalScale() > 0.0)
    {
      physicalScale = rw->GetPhysicalScale();
    }
  }
  const double farWorld = renderer->GetActiveCamera()->GetClippingRange()[1];
  const double farPhysical = farWorld / physicalScale;
  if (farPhysical > 10.0)
  {
    return std::max(1e-6, baseTolerance * (10.0 / farPhysical));
  }
  return baseTolerance;
}

void TransformToPhysical(vtkMatrix4x4* physicalToWorld, const double world[3], double w,
  double physical[3])
{
  vtkNew<vtkMatrix4x4> worldToPhysical;
  vtkMatrix4x4::Invert(physicalToWorld, worldToPhysical);
  const double in[4] = { world[0], world[1], world[2], w };
  double out[4];
  worldToPhysical->MultiplyPoint(in, out);
  std::copy(out, out + 3, physical);
}

bool GetHeadPhysicalPosition(vtkVRRenderWindow* renderWindow, double position[3])
{
  vtkMatrix4x4* pose =
    renderWindow->GetDeviceToPhysicalMatrixForDevice(vtkEventDataDevice::HeadMountedDisplay);
  if (!pose)
  {
    return false;
  }
  for (int i = 0; i < 3; ++i)
  {
    position[i] = pose->GetElement(i, 3);
  }
  return true;
}

bool IsThumbstick(vtkEventDataDevice3D* edd)
{
  return edd->GetInput() == vtkEventDataDeviceInput::Joystick ||
    edd->GetInput() == vtkEventDataDeviceInput::TrackPad;
}

bool ComputePanelWidgetCoords(vtkQWidgetRepresentation* panel, vtkEventDataDevice3D* edd,
  QPointF& widgetCoords, bool& insidePanel)
{
  insidePanel = false;
  if (!panel || !edd)
  {
    return false;
  }

  vtkPlaneSource* ps = panel->GetPlaneSource();
  vtkQWidgetTexture* tex = panel->GetQWidgetTexture();
  QWidget* widget = tex ? tex->GetWidget() : nullptr;
  if (!ps || !widget || widget->width() <= 0 || widget->height() <= 0)
  {
    return false;
  }

  vtkVector3d origin(ps->GetOrigin());
  vtkVector3d point1(ps->GetPoint1());
  vtkVector3d point2(ps->GetPoint2());
  vtkVector3d axis0 = point1 - origin;
  vtkVector3d axis1 = point2 - origin;
  const double len0 = vtkMath::Normalize(axis0.GetData());
  const double len1 = vtkMath::Normalize(axis1.GetData());
  if (len0 <= 0.0 || len1 <= 0.0)
  {
    return false;
  }

  vtkVector3d pnorm = axis0.Cross(axis1);
  if (vtkMath::Normalize(pnorm.GetData()) == 0.0)
  {
    return false;
  }

  vtkVector3d rpos;
  vtkVector3d rdir;
  edd->GetWorldPosition(rpos.GetData());
  edd->GetWorldDirection(rdir.GetData());
  const double denom = rdir.Dot(pnorm);
  if (std::abs(denom) <= 1e-6)
  {
    return false;
  }

  const double t = (origin - rpos).Dot(pnorm) / denom;
  if (t <= 0.0)
  {
    return false;
  }

  const vtkVector3d hit = rpos + rdir * t;
  const vtkVector3d rel = hit - origin;
  const double u = rel.Dot(axis0) / len0;
  const double v = rel.Dot(axis1) / len1;
  insidePanel = (u >= 0.0 && u <= 1.0 && v >= 0.0 && v <= 1.0);
  widgetCoords = QPointF(u * widget->width(), (1.0 - v) * widget->height());
  return true;
}

void UpdateSliderFromPanelCoords(QSlider* slider, QWidget* root, const QPointF& widgetCoords)
{
  if (!slider || !root)
  {
    return;
  }

  const QPoint originInRoot = slider->mapTo(root, QPoint(0, 0));
  const double localX = widgetCoords.x() - originInRoot.x();
  const double localY = widgetCoords.y() - originInRoot.y();

  QStyleOptionSlider opt;
  opt.initFrom(slider);
  opt.orientation = slider->orientation();
  opt.minimum = slider->minimum();
  opt.maximum = slider->maximum();
  opt.sliderPosition = slider->sliderPosition();
  opt.sliderValue = slider->value();
  opt.singleStep = slider->singleStep();
  opt.pageStep = slider->pageStep();
  opt.upsideDown = (slider->orientation() == Qt::Horizontal)
    ? (slider->invertedAppearance() != (opt.direction == Qt::RightToLeft))
    : !slider->invertedAppearance();
  opt.subControls = QStyle::SC_SliderGroove | QStyle::SC_SliderHandle;

  QStyle* style = slider->style();
  const QRect groove =
    style->subControlRect(QStyle::CC_Slider, &opt, QStyle::SC_SliderGroove, slider);
  const QRect handle =
    style->subControlRect(QStyle::CC_Slider, &opt, QStyle::SC_SliderHandle, slider);
  const QRect validGroove = groove.isValid() ? groove : slider->rect();

  int val = slider->value();
  if (slider->orientation() == Qt::Horizontal)
  {
    const int halfHandle = handle.width() / 2;
    const int minPos = validGroove.x() + halfHandle;
    const int maxPos = validGroove.right() - halfHandle;
    const int span = std::max(1, maxPos - minPos);
    const int pos = std::clamp(static_cast<int>(std::lround(localX)) - minPos, 0, span);
    val = QStyle::sliderValueFromPosition(
      slider->minimum(), slider->maximum(), pos, span, slider->invertedAppearance());
  }
  else
  {
    const int halfHandle = handle.height() / 2;
    const int minPos = validGroove.y() + halfHandle;
    const int maxPos = validGroove.bottom() - halfHandle;
    const int span = std::max(1, maxPos - minPos);
    const int pos = std::clamp(static_cast<int>(std::lround(localY)) - minPos, 0, span);
    val = QStyle::sliderValueFromPosition(
      slider->minimum(), slider->maximum(), pos, span, !slider->invertedAppearance());
  }
  slider->setValue(val);
}
}

//----------------------------------------------------------------------------
vtkStandardNewMacro(vtkPVXRInterfaceHelper);

//----------------------------------------------------------------------------
vtkPVXRInterfaceHelper::vtkPVXRInterfaceHelper()
  : Internals(new vtkPVXRInterfaceHelper::vtkInternals())
{
  this->CollaborationClient->SetHelper(this);
  this->Widgets->SetHelper(this);
  this->Internals->NavigationObserver->CollabClient = this->CollaborationClient.Get();
}

//----------------------------------------------------------------------------
vtkPVXRInterfaceHelper::~vtkPVXRInterfaceHelper() = default;

//==========================================================
// these methods mostly just forward to helper classes

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ExportLocationsAsSkyboxes(vtkSMViewProxy* view)
{
  this->SMView = view;
  this->Internals->View = vtkPVRenderView::SafeDownCast(view->GetClientSideView());

  // save the old values and create temp values to use
  vtkSmartPointer<vtkOpenGLRenderWindow> oldrw = this->Internals->RenderWindow;
  vtkSmartPointer<vtkOpenGLRenderer> oldr = this->Renderer;
  vtkSmartPointer<vtkRenderWindowInteractor> oldi = this->Internals->Interactor;
  this->Internals->RenderWindow =
    vtkOpenGLRenderWindow::SafeDownCast(vtkSmartPointer<vtkRenderWindow>::New());
  this->Renderer = vtkOpenGLRenderer::SafeDownCast(vtkSmartPointer<vtkRenderer>::New());
  this->Internals->RenderWindow->AddRenderer(this->Renderer);
  this->Internals->Interactor = vtkSmartPointer<vtkRenderWindowInteractor>::New();
  this->Internals->RenderWindow->SetInteractor(this->Internals->Interactor);

  this->Internals->Exporter->ExportLocationsAsSkyboxes(
    this, view, this->Internals->Locations, this->Renderer);

  // restore previous values
  this->Widgets->ReleaseGraphicsResources(); // must delete before the interactor
  this->Renderer = oldr;
  this->Internals->Interactor = oldi;
  this->Internals->RenderWindow = oldrw;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ExportLocationsAsView(vtkSMViewProxy* view)
{
  this->SMView = view;
  this->Internals->View = vtkPVRenderView::SafeDownCast(view->GetClientSideView());

  // save the old values and create temp values to use
  vtkSmartPointer<vtkOpenGLRenderWindow> oldrw = this->Internals->RenderWindow;
  vtkSmartPointer<vtkOpenGLRenderer> oldr = this->Renderer;
  vtkSmartPointer<vtkRenderWindowInteractor> oldi = this->Internals->Interactor;
  this->Internals->RenderWindow =
    vtkOpenGLRenderWindow::SafeDownCast(vtkSmartPointer<vtkRenderWindow>::New());
  this->Renderer = vtkOpenGLRenderer::SafeDownCast(vtkSmartPointer<vtkRenderer>::New());
  this->Internals->RenderWindow->AddRenderer(this->Renderer);
  this->Internals->Interactor = vtkSmartPointer<vtkRenderWindowInteractor>::New();
  this->Internals->RenderWindow->SetInteractor(this->Internals->Interactor);

  this->Internals->Exporter->ExportLocationsAsView(this, view, this->Internals->Locations);

  // restore previous values
  this->Widgets->ReleaseGraphicsResources(); // must delete before the interactor
  this->Renderer = oldr;
  this->Internals->Interactor = oldi;
  this->Internals->RenderWindow = oldrw;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::TakeMeasurement()
{
  this->ToggleShowControls();
  this->Widgets->TakeMeasurement(this->Internals->RenderWindow);
  this->SetShowRightControllerMarker(true);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::RemoveMeasurement()
{
  this->Widgets->RemoveMeasurement();
  this->SetShowRightControllerMarker(false);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetShowNavigationPanel(bool val)
{
  this->Widgets->SetShowNavigationPanel(val, this->Internals->RenderWindow);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetDefaultCropThickness(double val)
{
  this->Widgets->SetDefaultCropThickness(val);
}

//----------------------------------------------------------------------------
double vtkPVXRInterfaceHelper::GetDefaultCropThickness()
{
  return this->Widgets->GetDefaultCropThickness();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetEditableField(std::string val)
{
  this->Widgets->SetEditableField(val);
}

//----------------------------------------------------------------------------
std::string vtkPVXRInterfaceHelper::GetEditableField()
{
  return this->Widgets->GetEditableField();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::collabUpdateCropPlane(int index, double* origin, double* normal)
{
  this->Widgets->collabUpdateCropPlane(index, origin, normal);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::collabUpdateThickCrop(int index, double* matrix)
{
  this->Widgets->collabUpdateThickCrop(index, matrix);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::AddACropPlane(double* origin, double* normal)
{
  this->Widgets->AddACropPlane(origin, normal);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::RemoveAllCropPlanesAndThickCrops()
{
  this->collabRemoveAllCropPlanes();
  this->collabRemoveAllThickCrops();
  this->CollaborationClient->RemoveAllCropPlanes();
  this->CollaborationClient->RemoveAllThickCrops();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ShowCropPlanes(bool visible)
{
  this->Widgets->ShowCropPlanes(visible);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::collabRemoveAllCropPlanes()
{
  this->Widgets->collabRemoveAllCropPlanes();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::collabRemoveAllThickCrops()
{
  this->Widgets->collabRemoveAllThickCrops();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::AddAThickCrop(vtkTransform* intrans)
{
  this->Widgets->AddAThickCrop(intrans);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetCropSnapping(bool val)
{
  this->Widgets->SetCropSnapping(val);
}

// end of methods that mostly just forward to helper classes
//==========================================================

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetUseOpenXR(bool useOpenXr)
{
#if XRINTERFACE_HAS_OPENXR_SUPPORT
  this->UseOpenXR = useOpenXr;
#else
  if (useOpenXr)
  {
    vtkWarningMacro("Attempted to enable UseOpenXR without OpenXR support");
  }
#endif
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetUseOpenXRRemoting(bool useOpenXRRemoting)
{
#if XRINTERFACE_HAS_OPENXRREMOTING_SUPPORT
  this->UseOpenXRRemoting = useOpenXRRemoting;
#else
  if (useOpenXRRemoting)
  {
    vtkWarningMacro("Attempted to enable UseOpenXRRemoting without OpenXRRemoting support");
  }
#endif
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::CollaborationConnect()
{
  if (!this->Renderer)
  {
    return false;
  }

  // add observers to vr rays
  if (auto* ovr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
  {
    vtkVRModel* cmodel = ovr_rw->GetModelForDevice(vtkEventDataDevice::LeftController);
    if (cmodel)
    {
      cmodel->GetRay()->AddObserver(
        vtkCommand::ModifiedEvent, this, &vtkPVXRInterfaceHelper::EventCallback);
    }
    cmodel = ovr_rw->GetModelForDevice(vtkEventDataDevice::RightController);
    if (cmodel)
    {
      cmodel->GetRay()->AddObserver(
        vtkCommand::ModifiedEvent, this, &vtkPVXRInterfaceHelper::EventCallback);
    }
  }

  // Observer all navigation events (PhysicalToWorld matrix updated)
  this->Internals->RenderWindow->AddObserver(
    vtkRenderWindow::PhysicalToWorldMatrixModified, this->Internals->NavigationObserver);

  return this->CollaborationClient->Connect(this->Renderer);
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::CollaborationDisconnect()
{
  auto ovr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  if (ovr_rw)
  {
    vtkVRModel* cmodel = ovr_rw->GetModelForDevice(vtkEventDataDevice::LeftController);
    if (cmodel)
    {
      cmodel->GetRay()->RemoveObservers(vtkCommand::ModifiedEvent);
    }
    cmodel = ovr_rw->GetModelForDevice(vtkEventDataDevice::RightController);
    if (cmodel)
    {
      cmodel->GetRay()->RemoveObservers(vtkCommand::ModifiedEvent);
    }
  }

  this->Internals->RenderWindow->RemoveObserver(this->Internals->NavigationObserver);

  return this->CollaborationClient->Disconnect();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::LoadNextCameraPose()
{
  if (this->Internals->SavedCameraPoses.empty())
  {
    return;
  }

  this->Internals->LastCameraPoseIndex =
    (this->Internals->LastCameraPoseIndex + 1) % this->Internals->SavedCameraPoses.size();
  this->LoadCameraPose(this->Internals->LastCameraPoseIndex);
}

//----------------------------------------------------------------------------
QStringList vtkPVXRInterfaceHelper::GetCustomViewpointToolTips()
{
  QStringList output;
  for (std::size_t i = 0; i < this->Internals->SavedCameraPoses.size(); ++i)
  {
    output << QString::number(i);
  }

  return output;
}

//----------------------------------------------------------------------------
std::size_t vtkPVXRInterfaceHelper::GetNextPoseIndex()
{
  return this->Internals->SavedCameraPoses.size();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::LoadPoseInternal(vtkVRRenderWindow* vr_rw, std::size_t slot)
{
  if (slot < this->Internals->SavedCameraPoses.size())
  {
    // If we ever add ability to remove camera poses from the SavedCameraPoses
    // map, be sure to check that LastCameraPoseIndex isn't left holding a key
    // which is no longer valid.
    this->Internals->LastCameraPoseIndex = slot;
    vtkVRCamera::Pose pose = this->Internals->SavedCameraPoses[slot];
    vtkRenderer* ren = vr_rw->GetRenderers()->GetFirstRenderer();
    vtkVRCamera* cam = vtkVRCamera::SafeDownCast(ren->GetActiveCamera());
    cam->ApplyPoseToCamera(&pose, vr_rw);
    if (ren == this->Renderer)
    {
      this->UpdateClippingRange();
    }
    else
    {
      ren->ResetCameraClippingRange();
    }
    // NOLINTNEXTLINE(performance-no-int-to-ptr)
    auto slotPtr = reinterpret_cast<void*>(static_cast<std::uintptr_t>(slot));
    this->InvokeEvent(vtkCommand::LoadStateEvent, slotPtr);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::LoadCameraPose(std::size_t slot)
{
  if (this->Internals->RenderWindow)
  {
    if (auto* vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
    {
      this->LoadPoseInternal(vr_rw, slot);
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SavePoseInternal(vtkVRRenderWindow* vr_rw, std::size_t slot)
{
  if (slot >= this->Internals->SavedCameraPoses.size())
  {
    this->Internals->SavedCameraPoses.resize(slot + 1);
  }

  vtkVRCamera::Pose& pose = this->Internals->SavedCameraPoses[slot];
  vtkRenderer* ren = vr_rw->GetRenderers()->GetFirstRenderer();
  vtkVRCamera* cam = vtkVRCamera::SafeDownCast(ren->GetActiveCamera());
  cam->SetPoseFromCamera(&pose, vr_rw);
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  auto slotPtr = reinterpret_cast<void*>(static_cast<std::uintptr_t>(slot));
  this->InvokeEvent(vtkCommand::SaveStateEvent, slotPtr);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SaveCameraPose(std::size_t slot)
{
  constexpr std::size_t maxSlots = 6; // maximum number of saved camera poses
  if (slot >= maxSlots)
  {
    return;
  }

  if (this->Internals->RenderWindow)
  {
    auto vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
    if (vr_rw)
    {
      this->SavePoseInternal(vr_rw, slot);
    }
    else
    {
      this->SaveLocationState(slot);
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ClearCameraPoses()
{
  this->Internals->SavedCameraPoses.clear();
  this->Internals->Locations.clear();
  this->Internals->LastCameraPoseIndex = 0;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::collabGoToPose(
  vtkVRCamera::Pose* pose, double* collabTrans, double* collabDir)
{
  if (auto* vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
  {
    vtkVRCamera* cam = vtkVRCamera::SafeDownCast(this->Renderer->GetActiveCamera());
    cam->ApplyPoseToCamera(pose, vr_rw);
    this->UpdateClippingRange();
    vr_rw->UpdateHMDMatrixPose();
    vr_rw->SetPhysicalTranslation(collabTrans);
    vr_rw->SetPhysicalViewDirection(collabDir);
    vr_rw->UpdateHMDMatrixPose();
  }
  else
  {
    this->XRInterfacePolyfill->ApplyPose(pose, this->Renderer, this->Internals->RenderWindow);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ComeToMe()
{
  // get the current pose
  if (this->Internals->RenderWindow)
  {
    if (auto* vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
    {
      vtkVRCamera* cam = vtkVRCamera::SafeDownCast(this->Renderer->GetActiveCamera());
      vtkVRCamera::Pose pose;
      cam->SetPoseFromCamera(&pose, vr_rw);
      double* collabTrans = this->XRInterfacePolyfill->GetPhysicalTranslation();
      double* collabDir = this->XRInterfacePolyfill->GetPhysicalViewDirection();
      this->CollaborationClient->GoToPose(pose, collabTrans, collabDir);
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetViewUp(const std::string& axis)
{
  if (vtkVRRenderWindow* renWin = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
  {
    if (axis == "+X")
    {
      renWin->SetPhysicalViewUp(1.0, 0.0, 0.0);
      renWin->SetPhysicalViewDirection(0.0, 0.0, -1.0);
    }
    else if (axis == "-X")
    {
      renWin->SetPhysicalViewUp(-1.0, 0.0, 0.0);
      renWin->SetPhysicalViewDirection(0.0, 0.0, 1.0);
    }
    else if (axis == "+Y")
    {
      renWin->SetPhysicalViewUp(0.0, 1.0, 0.0);
      renWin->SetPhysicalViewDirection(-1.0, 0.0, 0.0);
    }
    else if (axis == "-Y")
    {
      renWin->SetPhysicalViewUp(0.0, -1.0, 0.0);
      renWin->SetPhysicalViewDirection(1.0, 0.0, 0.0);
    }
    else if (axis == "+Z")
    {
      renWin->SetPhysicalViewUp(0.0, 0.0, 1.0);
      renWin->SetPhysicalViewDirection(0.0, -1.0, 0.0);
    }
    else if (axis == "-Z")
    {
      renWin->SetPhysicalViewUp(0.0, 0.0, -1.0);
      renWin->SetPhysicalViewDirection(0.0, 1.0, 0.0);
    }

    this->UpdateWorldFloor();

    // Close menu
    this->ToggleShowControls();
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetScaleFactor(float val)
{
  auto style = this->Internals->Interactor
    ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
    : nullptr;
  if (style)
  {
    style->SetScale(this->Renderer->GetActiveCamera(), 1.0 / val);
    this->UpdateClippingRange();
    this->UpdateWorldFloor();
    this->ToggleShowControls();
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetMotionFactor(float val)
{
  auto style = this->Internals->Interactor
    ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
    : nullptr;
  if (style)
  {
    style->SetDollyPhysicalSpeed(val);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetBaseStationVisibility(bool v)
{
  if (this->BaseStationVisibility == v)
  {
    return;
  }

  this->BaseStationVisibility = v;
  if (this->Internals->RenderWindow)
  {
    if (auto* vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
    {
      vr_rw->SetBaseStationVisibility(v);
      this->Modified();
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ToggleShowControls()
{
  // only show when in VR not simulated
  if (auto* vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
  {
    this->Internals->QWidgetWidget->CreateDefaultRepresentation();
    this->Internals->QWidgetWidget->SetWidget(this->XRInterfaceControls);
    this->XRInterfaceControls->show();
    this->Internals->QWidgetWidget->SetCurrentRenderer(this->Renderer);
    this->Internals->QWidgetWidget->SetInteractor(this->Internals->Interactor);

    if (!this->Internals->QWidgetWidget->GetEnabled())
    {
      // place widget in front of the viewer, facing them
      double aspect = static_cast<double>(this->XRInterfaceControls->height()) /
        this->XRInterfaceControls->width();
      double scale = vr_rw->GetPhysicalScale();

      vtkVector3d camPos;
      this->Renderer->GetActiveCamera()->GetPosition(camPos.GetData());
      vtkVector3d camDOP;
      this->Renderer->GetActiveCamera()->GetDirectionOfProjection(camDOP.GetData());
      vtkVector3d physUp;
      vr_rw->GetPhysicalViewUp(physUp.GetData());

      // orthogonalize dop to vup
      camDOP = camDOP - physUp * camDOP.Dot(physUp);
      camDOP.Normalize();
      vtkVector3d vRight;
      vRight = camDOP.Cross(physUp);
      vtkVector3d center = camPos + camDOP * scale * 2.0;

      vtkPlaneSource* ps =
        this->Internals->QWidgetWidget->GetQWidgetRepresentation()->GetPlaneSource();

      vtkVector3d pos = center - 1.3 * physUp * scale * aspect - vRight * scale;
      ps->SetOrigin(pos.GetData());
      pos = center - 1.3 * physUp * scale * aspect + vRight * scale;
      ps->SetPoint1(pos.GetData());
      pos = center + 0.7 * physUp * scale * aspect - vRight * scale;
      ps->SetPoint2(pos.GetData());

      this->Internals->QWidgetWidget->SetInteractor(this->Internals->Interactor);
      this->Internals->QWidgetWidget->SetCurrentRenderer(this->Renderer);
      this->Internals->QWidgetWidget->SetEnabled(1);
      vtkVRModel* vrmodel = vr_rw->GetModelForDevice(vtkEventDataDevice::RightController);
      vrmodel->SetShowRay(true);
      vrmodel->SetRayLength(this->Renderer->GetActiveCamera()->GetClippingRange()[1]);
    }
    else
    {
      this->EndMenuSliderDrag();
      this->Internals->QWidgetWidget->SetEnabled(0);
      this->NeedStillRender = true;
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetDrawControls(bool val)
{
  auto style = this->Internals->Interactor
    ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
    : nullptr;
  if (style)
  {
    style->SetDrawControls(val);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::collabAddPointToSource(std::string const& name, double const* pnt)
{
  vtkSMSourceProxy* source = vtkSMSourceProxy::SafeDownCast(
    pqActiveObjects::instance().proxyManager()->GetProxy("sources", name.c_str()));

  // first try addPoint
  vtkSMProperty* property = source->GetProperty("Points");
  // maybe a parametric function with points?
  if (!property)
  {
    property = source->GetProperty("ParametricFunction");
    if (property)
    {
      vtkSMPropertyHelper ptshelper(property);
      vtkSMProxy* param = ptshelper.GetAsProxy();
      property = nullptr;
      if (param)
      {
        property = param->GetProperty("Points");
      }
    }
  }

  if (property)
  {
    vtkSMPropertyHelper ptshelper(property);
    std::vector<double> pts = ptshelper.GetDoubleArray();
    pts.push_back(pnt[0]);
    pts.push_back(pnt[1]);
    pts.push_back(pnt[2]);
    ptshelper.SetNumberOfElements(static_cast<unsigned int>(pts.size()));
    ptshelper.Set(pts.data(), static_cast<unsigned int>(pts.size()));
  }

  source->UpdateVTKObjects();
  this->NeedStillRender = true;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::AddPointToSource(double const* pnt)
{
  // Get the selected node and try adding the point to that
  pqPipelineSource* psrc = this->XRInterfaceControls->GetSelectedPipelineSource();
  if (!psrc)
  {
    return;
  }
  vtkSMSourceProxy* source = psrc->getSourceProxy();
  if (!source)
  {
    return;
  }
  std::string name = psrc->getSMName().toUtf8().data();

  this->collabAddPointToSource(name, pnt);

  this->CollaborationClient->AddPointToSource(name, pnt);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetEditableFieldValue(std::string value)
{
  this->Widgets->SetEditableFieldValue(value);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetHoverPick(bool val)
{
  auto style = this->Internals->Interactor
    ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
    : nullptr;
  if (style)
  {
    style->SetHoverPick(val);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetShowRightControllerMarker(bool visibility)
{
  vtkVRRenderer* ren = vtkVRRenderer::SafeDownCast(this->Renderer);

  if (!ren)
  {
    return;
  }

  // Check that the marker is not used anywhere before removing it
  if (!visibility &&
    (this->RightTriggerMode == vtkPVXRInterfaceHelper::ADD_POINT_TO_SOURCE ||
      this->RightTriggerMode == vtkPVXRInterfaceHelper::GRAB ||
      this->Widgets->IsMeasurementEnabled()))
  {
    return;
  }

  ren->SetShowRightMarker(visibility);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetRightTriggerMode(int index)
{
  this->HideBillboard();
  this->CollaborationClient->HideBillboard();
  this->RightTriggerMode = static_cast<vtkPVXRInterfaceHelper::RightTriggerAction>(index);
  this->EndOrbit();
  this->EndAllPropGrabs();
  this->EndMenuSliderDrag();

  auto style = this->Internals->Interactor
    ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
    : nullptr;
  if (!style)
  {
    return;
  }

  style->HidePickActor();

  if (auto* vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
  {
    const bool showRay = this->Internals->QWidgetWidget->GetEnabled() ||
      this->RightTriggerMode == PICK || this->RightTriggerMode == GRAB ||
      this->RightTriggerMode == ORBIT;
    for (const auto device :
      { vtkEventDataDevice::LeftController, vtkEventDataDevice::RightController })
    {
      if (vtkVRModel* vrmodel = vr_rw->GetModelForDevice(device))
      {
        vrmodel->SetShowRay(showRay);
      }
    }

    style->GrabWithRayOff();

    switch (this->RightTriggerMode)
    {
      case vtkPVXRInterfaceHelper::ADD_POINT_TO_SOURCE:
      {
        this->SetShowRightControllerMarker(true);
        break;
      }
      case vtkPVXRInterfaceHelper::GRAB:
        // Handled by Unity XRI-style near+ray grab in InteractorEventCallback.
        this->SetShowRightControllerMarker(true);
        style->MapInputToAction(vtkCommand::Select3DEvent, VTKIS_NONE);
        style->GrabWithRayOn();
        break;
      case vtkPVXRInterfaceHelper::PICK:
        // Handled by Unity XRI-style ray grab in InteractorEventCallback.
        this->SetShowRightControllerMarker(false);
        style->MapInputToAction(vtkCommand::Select3DEvent, VTKIS_NONE);
        style->GrabWithRayOn();
        break;
      case vtkPVXRInterfaceHelper::INTERACTIVE_CROP:
        this->SetShowRightControllerMarker(false);
        style->MapInputToAction(vtkCommand::Select3DEvent, VTKIS_CLIP);
        break;
      case vtkPVXRInterfaceHelper::PROBE:
        this->SetShowRightControllerMarker(false);
        style->MapInputToAction(vtkCommand::Select3DEvent, VTKIS_PICK);
        break;
      case vtkPVXRInterfaceHelper::TELEPORTATION:
        this->SetShowRightControllerMarker(false);
        style->MapInputToAction(vtkCommand::Select3DEvent, VTKIS_TELEPORTATION);
        style->GrabWithRayOn();
        break;
      case vtkPVXRInterfaceHelper::ORBIT:
        // The trigger is handled in InteractorEventCallback, the style only
        // draws the ray.
        this->SetShowRightControllerMarker(false);
        style->MapInputToAction(vtkCommand::Select3DEvent, VTKIS_NONE);
        style->GrabWithRayOn();
        break;
      default:
        break;
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetMovementStyle(int index)
{
  this->StopFlyMovement();
  // Get interactor style
  auto interactorStyle = this->Internals->Interactor
    ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
    : nullptr;

  if (interactorStyle)
  {
    interactorStyle->SetStyle(static_cast<vtkVRInteractorStyle::MovementStyle>(index));
  }
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::InteractorEventCallback(
  vtkObject*, unsigned long eventID, void* calldata)
{
  vtkEventData* edata = static_cast<vtkEventData*>(calldata);
  this->Widgets->SetLastEventData(edata);
  vtkEventDataDevice3D* edd = edata->GetAsEventDataDevice3D();
  auto& orbit = this->Internals->Orbit;

  if (edd &&
    (eventID == vtkCommand::ViewerMovement3DEvent || eventID == vtkCommand::Elevation3DEvent))
  {
    if (this->Widgets->AdjustRemoteCropPlaneDistance(edd))
    {
      return true;
    }

    if (this->AdjustPropGrabAnchor(edd))
    {
      return true;
    }

    // While orbiting, pushing either thumbstick forward or back moves the
    // viewer toward or away from the pivot instead of walking.
    if (orbit.Active)
    {
      if (edd->GetAction() == vtkEventDataAction::Release)
      {
        orbit.StickY = 0.0;
      }
      else if (edd->GetAction() != vtkEventDataAction::Press && IsThumbstick(edd))
      {
        // Press comes from touching the stick and carries no position
        orbit.StickY = ApplyDeadZone(edd->GetTrackPadPosition()[1]);
      }
      return true;
    }

    if (eventID == vtkCommand::ViewerMovement3DEvent)
    {
      auto* style = this->Internals->Interactor
        ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
        : nullptr;
      if (style && style->GetStyle() == vtkVRInteractorStyle::FLY_STYLE)
      {
        this->HandleFlyMovement(edd);
        return true;
      }
    }

    if (eventID == vtkCommand::Elevation3DEvent)
    {
      this->HandleSnapTurn(edd);
      auto* style = this->Internals->Interactor
        ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
        : nullptr;
      if (style && style->GetStyle() == vtkVRInteractorStyle::FLY_STYLE)
      {
        this->HandleFlyElevation(edd);
        return true;
      }
    }
  }

  if (edd && edd->GetDevice() == vtkEventDataDevice::LeftController &&
    edd->GetAction() == vtkEventDataAction::Press && eventID == vtkCommand::NextPose3DEvent)
  {
    this->LoadNextCameraPose();
    return true;
  }

  if (edd && edd->GetDevice() == vtkEventDataDevice::LeftController &&
    this->Widgets->GetNavigationPanelVisibility() && eventID == vtkCommand::Move3DEvent /* &&
      cam->GetLeftEye() */)
  {
    this->Widgets->UpdateNavigationText(edd, this->Internals->RenderWindow);
  }

  if (edd && eventID == vtkCommand::Move3DEvent)
  {
    if (edd->GetDevice() == vtkEventDataDevice::HeadMountedDisplay)
    {
      double headDir[3];
      edd->GetWorldDirection(headDir);
      if (vtkMath::Normalize(headDir) > 0.0)
      {
        std::copy(headDir, headDir + 3, this->Internals->HeadsetWorldDirection);
        this->Internals->HasHeadsetDirection = true;
      }
      if (this->Internals->Fly.Active)
      {
        this->UpdateFlyMovement();
      }
    }

    if (this->UpdateMenuSliderDrag(edd))
    {
      return true;
    }

    if (this->Widgets->UpdateRemoteCropPlaneInteraction(edd))
    {
      return true;
    }

    // Do not consume Move3DEvent during prop grab or orbit so controller rays
    // stay updated in vtkVRInteractorStyle.
    this->UpdatePropGrab(edd);

    if (orbit.Active && edd->GetDevice() == orbit.Device)
    {
      this->UpdateOrbit(edd);
      return true;
    }
  }

  // handle triggers
  if (edd && eventID == vtkCommand::Select3DEvent)
  {
    if (this->Internals->SliderDrag.Active)
    {
      if (edd->GetAction() == vtkEventDataAction::Release)
      {
        this->HandleMenuSliderSelect(edd);
      }
      return true;
    }

    // Always finish a ray drag of a plane widget, whatever else is going on
    if (edd->GetAction() == vtkEventDataAction::Release &&
      this->Widgets->HandleRemoteCropPlaneSelect(edd))
    {
      return true;
    }

    const int devIdx = static_cast<int>(edd->GetDevice());
    if (devIdx >= 0 && devIdx < vtkEventDataNumberOfDevices &&
      this->Internals->PropGrabs[devIdx].Active)
    {
      if (edd->GetAction() == vtkEventDataAction::Release)
      {
        this->EndPropGrab(edd->GetDevice());
      }
      return true;
    }

    if (orbit.Active)
    {
      if (edd->GetDevice() == orbit.Device && edd->GetAction() == vtkEventDataAction::Release)
      {
        this->EndOrbit();
      }
      return true;
    }

    // Pass events on to the XR menu when it is aimed at (the menu only listens
    // to the right controller). Other trigger modes keep the historical
    // behavior of ignoring the scene while the menu is open.
    if (this->Internals->QWidgetWidget->GetEnabled())
    {
      if (this->HandleMenuSliderSelect(edd))
      {
        return true;
      }

      auto* panel = this->Internals->QWidgetWidget->GetQWidgetRepresentation();
      const bool panelAimedAt = edd->GetDevice() == vtkEventDataDevice::RightController &&
        panel && panel->GetInteractionState() != vtkQWidgetRepresentation::Outside;
      if (panelAimedAt ||
        (this->RightTriggerMode != vtkPVXRInterfaceHelper::ORBIT &&
          !this->Internals->PendingSurfacePick))
      {
        return false;
      }
    }

    // A surface pick was requested from the XR menu
    if (this->Internals->PendingSurfacePick)
    {
      if (edd->GetAction() == vtkEventDataAction::Press)
      {
        auto callback = std::move(this->Internals->PendingSurfacePick);
        this->Internals->PendingSurfacePick = nullptr;

        double position[3] = { 0.0, 0.0, 0.0 };
        double normal[3] = { 0.0, 0.0, 1.0 };
        const bool hit = this->PickAlongRay(edd, position, normal);
        callback(hit, position, normal);
      }
      return true;
    }

    // in add point mode, then do that
    if (this->RightTriggerMode == vtkPVXRInterfaceHelper::ADD_POINT_TO_SOURCE)
    {
      if (edd->GetAction() == vtkEventDataAction::Press)
      {
        double pos[4];
        edd->GetWorldPosition(pos);
        this->AddPointToSource(pos);
      }
      return true;
    }

    // Crop and slice planes can be dragged from a distance with the ray
    bool touchingWidget = false;
    if ((this->RightTriggerMode == vtkPVXRInterfaceHelper::PICK ||
          this->RightTriggerMode == vtkPVXRInterfaceHelper::ORBIT ||
          this->RightTriggerMode == vtkPVXRInterfaceHelper::GRAB) &&
      this->Widgets->HandleRemoteCropPlaneSelect(edd, &touchingWidget))
    {
      this->StopFlyMovement();
      return true;
    }

    if (!touchingWidget && edd->GetAction() == vtkEventDataAction::Press)
    {
      if (this->RightTriggerMode == vtkPVXRInterfaceHelper::ORBIT)
      {
        this->StartOrbit(edd);
        return true;
      }
      if (this->RightTriggerMode == vtkPVXRInterfaceHelper::GRAB)
      {
        if (this->StartPropGrab(edd, /*allowNearGrab=*/true))
        {
          return true;
        }
      }
      if (this->RightTriggerMode == vtkPVXRInterfaceHelper::PICK)
      {
        if (this->StartPropGrab(edd, /*allowNearGrab=*/false))
        {
          return true;
        }
      }
    }

    // otherwise let it pass onto someone else to handle
  }

  return false;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::RequestSurfacePick(SurfacePickCallback callback)
{
  this->Internals->PendingSurfacePick = std::move(callback);
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::PickAlongRay(
  vtkEventDataDevice3D* edd, double position[3], double normal[3])
{
  if (!this->Renderer || !edd)
  {
    return false;
  }

  // Only pick the ParaView data, not the widgets, floor or menu
  vtkNew<vtkCellPicker> picker;
  picker->PickFromListOn();
  bool hasCandidates = false;
  vtkCollectionSimpleIterator pit;
  vtkProp* prop;
  for (this->AddedProps->InitTraversal(pit); (prop = this->AddedProps->GetNextProp(pit));)
  {
    if (prop->GetVisibility() && prop->GetPickable())
    {
      picker->AddPickList(prop);
      hasCandidates = true;
    }
  }
  if (!hasCandidates)
  {
    return false;
  }

  double origin[3];
  double orientation[4];
  edd->GetWorldPosition(origin);
  edd->GetWorldOrientation(orientation);

  picker->SetTolerance(ScalePickToleranceForClippingRange(this->Renderer, 0.002));
  if (!picker->Pick3DRay(origin, orientation, this->Renderer))
  {
    picker->SetTolerance(ScalePickToleranceForClippingRange(this->Renderer, 0.015));
    if (!picker->Pick3DRay(origin, orientation, this->Renderer))
    {
      return false;
    }
  }

  picker->GetPickPosition(position);
  picker->GetPickNormal(normal);
  return true;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::GetVisibleDataCenter(double center[3])
{
  vtkBoundingBox bbox;
  vtkCollectionSimpleIterator pit;
  vtkProp* prop;
  for (this->AddedProps->InitTraversal(pit); (prop = this->AddedProps->GetNextProp(pit));)
  {
    const double* bounds =
      prop->GetVisibility() && prop->GetUseBounds() ? prop->GetBounds() : nullptr;
    if (bounds && vtkBoundingBox::IsValid(bounds))
    {
      bbox.AddBounds(bounds);
    }
  }
  if (!bbox.IsValid())
  {
    return false;
  }
  bbox.GetCenter(center);
  return true;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetPhysicalToWorldMatrix(vtkMatrix4x4* matrix)
{
  auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  if (!renderWindow || !matrix)
  {
    return;
  }

  // Keep the menu panel where it is relative to the user
  vtkNew<vtkMatrix4x4> previous;
  renderWindow->GetPhysicalToWorldMatrix(previous);
  vtkPlaneSource* panel = this->Internals->QWidgetWidget->GetEnabled()
    ? this->Internals->QWidgetWidget->GetQWidgetRepresentation()->GetPlaneSource()
    : nullptr;
  double panelPoints[3][3];
  if (panel)
  {
    TransformToPhysical(previous, panel->GetOrigin(), 1.0, panelPoints[0]);
    TransformToPhysical(previous, panel->GetPoint1(), 1.0, panelPoints[1]);
    TransformToPhysical(previous, panel->GetPoint2(), 1.0, panelPoints[2]);
  }

  // vtkRenderWindow::SetPhysicalToWorldMatrix ignores changes smaller than
  // 1e-3 which makes slow orbits stutter, so set the members directly.
  double xAxis[3];
  double yAxis[3];
  double zAxis[3];
  for (int row = 0; row < 3; ++row)
  {
    xAxis[row] = matrix->GetElement(row, 0);
    yAxis[row] = matrix->GetElement(row, 1);
    zAxis[row] = matrix->GetElement(row, 2);
  }
  const double scale = vtkMath::Norm(xAxis);
  if (scale <= 0.0 || vtkMath::Normalize(yAxis) == 0.0 || vtkMath::Normalize(zAxis) == 0.0)
  {
    return;
  }
  renderWindow->SetPhysicalViewUp(yAxis);
  renderWindow->SetPhysicalViewDirection(-zAxis[0], -zAxis[1], -zAxis[2]);
  renderWindow->SetPhysicalTranslation(
    -matrix->GetElement(0, 3), -matrix->GetElement(1, 3), -matrix->GetElement(2, 3));
  renderWindow->SetPhysicalScale(scale);

  if (panel)
  {
    double point[4];
    const auto toWorld = [&](const double physical[3])
    {
      const double in[4] = { physical[0], physical[1], physical[2], 1.0 };
      matrix->MultiplyPoint(in, point);
      return point;
    };
    panel->SetOrigin(toWorld(panelPoints[0]));
    panel->SetPoint1(toWorld(panelPoints[1]));
    panel->SetPoint2(toWorld(panelPoints[2]));
  }

  if (this->Renderer)
  {
    this->UpdateClippingRange();
  }
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::StartOrbit(vtkEventDataDevice3D* edd)
{
  auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  if (!renderWindow || !edd)
  {
    return false;
  }

  double rayOrigin[3];
  double rayDirection[3];
  double rayOrientation[4];
  edd->GetWorldPosition(rayOrigin);
  edd->GetWorldDirection(rayDirection);
  edd->GetWorldOrientation(rayOrientation);
  if (vtkMath::Normalize(rayDirection) == 0.0)
  {
    return false;
  }

  const double scale =
    renderWindow->GetPhysicalScale() > 0.0 ? renderWindow->GetPhysicalScale() : 1.0;

  // Orbit around the exact point at the end of the controller ray where interaction started.
  double pivot[3];
  double normal[3];
  bool hit = this->PickAlongRay(edd, pivot, normal);
  if (!hit && this->Internals->ShowFloor && this->Internals->WorldFloorActor && this->Renderer &&
    this->Renderer->HasViewProp(this->Internals->WorldFloorActor))
  {
    vtkNew<vtkCellPicker> floorPicker;
    floorPicker->PickFromListOn();
    floorPicker->SetTolerance(ScalePickToleranceForClippingRange(this->Renderer, 0.005));
    floorPicker->AddPickList(this->Internals->WorldFloorActor);
    if (floorPicker->Pick3DRay(rayOrigin, rayOrientation, this->Renderer))
    {
      floorPicker->GetPickPosition(pivot);
      hit = true;
    }
  }
  if (!hit)
  {
    double rayEndDist = 2.0 * scale;
    double dataCenter[3];
    if (this->GetVisibleDataCenter(dataCenter))
    {
      double toCenter[3];
      vtkMath::Subtract(dataCenter, rayOrigin, toCenter);
      const double proj = vtkMath::Dot(toCenter, rayDirection);
      if (proj > 0.2 * scale)
      {
        rayEndDist = std::clamp(proj, 0.2 * scale, 20.0 * scale);
      }
    }
    for (int i = 0; i < 3; ++i)
    {
      pivot[i] = rayOrigin[i] + rayEndDist * rayDirection[i];
    }
  }

  this->StopFlyMovement();

  auto& orbit = this->Internals->Orbit;
  vtkNew<vtkMatrix4x4> baseMatrix;
  renderWindow->GetPhysicalToWorldMatrix(baseMatrix);
  orbit.BaseScale = renderWindow->GetPhysicalScale();
  if (orbit.BaseScale <= 0.0)
  {
    orbit.BaseScale = 1.0;
  }
  std::copy(pivot, pivot + 3, orbit.WorldPivot);

  double* vup = renderWindow->GetPhysicalViewUp();
  std::copy(vup, vup + 3, orbit.WorldUp);
  if (vtkMath::Normalize(orbit.WorldUp) == 0.0)
  {
    orbit.WorldUp[0] = 0.0;
    orbit.WorldUp[1] = 1.0;
    orbit.WorldUp[2] = 0.0;
  }

  double* dop = renderWindow->GetPhysicalViewDirection();
  const double dopUp = vtkMath::Dot(dop, orbit.WorldUp);
  for (int i = 0; i < 3; ++i)
  {
    orbit.BaseViewDir[i] = dop[i] - dopUp * orbit.WorldUp[i];
  }
  if (vtkMath::Normalize(orbit.BaseViewDir) < 1e-6)
  {
    double fallbackAxis[3] = { 0.0, 0.0, -1.0 };
    if (std::abs(vtkMath::Dot(fallbackAxis, orbit.WorldUp)) > 0.9)
    {
      fallbackAxis[0] = 1.0;
      fallbackAxis[2] = 0.0;
    }
    vtkMath::Cross(fallbackAxis, orbit.WorldUp, orbit.BaseViewDir);
    vtkMath::Normalize(orbit.BaseViewDir);
  }

  double worldDirection[3];
  edd->GetWorldDirection(worldDirection);
  TransformToPhysical(baseMatrix, worldDirection, 0.0, orbit.BaseDirection);
  if (vtkMath::Normalize(orbit.BaseDirection) == 0.0)
  {
    return false;
  }

  if (!GetHeadPhysicalPosition(renderWindow, orbit.BaseHeadPhysical))
  {
    orbit.BaseHeadPhysical[0] = 0.0;
    orbit.BaseHeadPhysical[1] = 0.0;
    orbit.BaseHeadPhysical[2] = 0.0;
  }
  const double headIn[4] = {
    orbit.BaseHeadPhysical[0],
    orbit.BaseHeadPhysical[1],
    orbit.BaseHeadPhysical[2],
    1.0,
  };
  double baseHeadWorld[4];
  baseMatrix->MultiplyPoint(headIn, baseHeadWorld);

  double baseOffset[3];
  vtkMath::Subtract(baseHeadWorld, orbit.WorldPivot, baseOffset);
  orbit.Radius = vtkMath::Norm(baseOffset);
  if (orbit.Radius < 1e-6 * orbit.BaseScale)
  {
    orbit.Radius = orbit.BaseScale;
    for (int i = 0; i < 3; ++i)
    {
      baseOffset[i] = -orbit.Radius * orbit.BaseViewDir[i];
    }
  }
  orbit.BaseElevation =
    std::asin(std::clamp(vtkMath::Dot(baseOffset, orbit.WorldUp) / orbit.Radius, -1.0, 1.0));

  const double offsetUp = vtkMath::Dot(baseOffset, orbit.WorldUp);
  for (int i = 0; i < 3; ++i)
  {
    orbit.BaseHorizRadial[i] = baseOffset[i] - offsetUp * orbit.WorldUp[i];
  }
  if (vtkMath::Normalize(orbit.BaseHorizRadial) < 1e-6)
  {
    for (int i = 0; i < 3; ++i)
    {
      orbit.BaseHorizRadial[i] = -orbit.BaseViewDir[i];
    }
  }

  // Thumbsticks dolly while orbiting: stop any walking in progress, its end
  // event would be swallowed and the viewer would keep drifting.
  if (auto* style =
        vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle()))
  {
    for (const auto device :
      { vtkEventDataDevice::LeftController, vtkEventDataDevice::RightController })
    {
      const int state = style->GetInteractionState(device);
      if (state == VTKIS_DOLLY || state == VTKIS_GROUNDMOVEMENT || state == VTKIS_ELEVATION)
      {
        style->SetInteractionState(device, VTKIS_NONE);
      }
    }
  }

  orbit.Active = true;
  orbit.Device = edd->GetDevice();
  orbit.StickY = 0.0;
  orbit.LastUpdateTime = vtkTimerLog::GetUniversalTime();

  this->ShowOrbitPivot(orbit.WorldPivot,
    std::clamp(0.012 * orbit.Radius, 0.008 * orbit.BaseScale, 0.04 * orbit.BaseScale));
  if (vtkVRModel* mod = renderWindow->GetModelForDevice(orbit.Device))
  {
    mod->SetShowRay(true);
    mod->SetRayLength(std::sqrt(vtkMath::Distance2BetweenPoints(rayOrigin, orbit.WorldPivot)));
    mod->SetRayColor(0.2, 0.85, 1.0);
  }
  return true;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::UpdateOrbit(vtkEventDataDevice3D* edd)
{
  auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  auto& orbit = this->Internals->Orbit;
  if (!renderWindow || !orbit.Active)
  {
    return;
  }

  const double now = vtkTimerLog::GetUniversalTime();
  const double elapsed = std::clamp(now - orbit.LastUpdateTime, 0.0, 0.1);
  orbit.LastUpdateTime = now;

  // Controller ray in physical coordinates. The event was computed with the
  // current physical to world matrix.
  vtkNew<vtkMatrix4x4> current;
  renderWindow->GetPhysicalToWorldMatrix(current);
  double worldDirection[3];
  edd->GetWorldDirection(worldDirection);
  double direction[3];
  TransformToPhysical(current, worldDirection, 0.0, direction);
  if (vtkMath::Normalize(direction) == 0.0)
  {
    return;
  }

  // Sweeping the ray left/right moves the user's POV horizontally around the
  // pivot and up/down changes elevation while keeping the data, horizon, and
  // world-anchored floor fixed.
  double base[3] = { orbit.BaseDirection[0], 0.0, orbit.BaseDirection[2] };
  double now2D[3] = { direction[0], 0.0, direction[2] };
  double yaw = 0.0;
  if (vtkMath::Normalize(base) > 1e-6 && vtkMath::Normalize(now2D) > 1e-6)
  {
    yaw = std::atan2(base[2] * now2D[0] - base[0] * now2D[2], vtkMath::Dot(base, now2D));
  }
  const double pitch = std::asin(std::clamp(direction[1], -1.0, 1.0)) -
    std::asin(std::clamp(orbit.BaseDirection[1], -1.0, 1.0));

  if (orbit.StickY != 0.0 && elapsed > 0.0)
  {
    orbit.Radius = std::max(OrbitMinimumDistance * orbit.BaseScale,
      orbit.Radius * std::exp(-orbit.StickY * OrbitDollySpeed * elapsed));
  }

  vtkNew<vtkMatrix4x4> yawRot;
  vtkMatrix4x4::MatrixFromRotation(vtkMath::DegreesFromRadians(OrbitGain * yaw), orbit.WorldUp[0],
    orbit.WorldUp[1], orbit.WorldUp[2], yawRot);

  const double baseHoriz4[4] = {
    orbit.BaseHorizRadial[0],
    orbit.BaseHorizRadial[1],
    orbit.BaseHorizRadial[2],
    0.0,
  };
  double newHoriz4[4];
  yawRot->MultiplyPoint(baseHoriz4, newHoriz4);
  double newHoriz[3] = { newHoriz4[0], newHoriz4[1], newHoriz4[2] };
  vtkMath::Normalize(newHoriz);

  const double baseView4[4] = {
    orbit.BaseViewDir[0],
    orbit.BaseViewDir[1],
    orbit.BaseViewDir[2],
    0.0,
  };
  double newView4[4];
  yawRot->MultiplyPoint(baseView4, newView4);
  double newViewDir[3] = { newView4[0], newView4[1], newView4[2] };
  const double viewUpProj = vtkMath::Dot(newViewDir, orbit.WorldUp);
  for (int i = 0; i < 3; ++i)
  {
    newViewDir[i] -= viewUpProj * orbit.WorldUp[i];
  }
  vtkMath::Normalize(newViewDir);

  const double maxElev = vtkMath::RadiansFromDegrees(80.0);
  const double newElev =
    std::clamp(orbit.BaseElevation - OrbitGain * pitch, -maxElev, maxElev);
  const double cosElev = std::cos(newElev);
  const double sinElev = std::sin(newElev);
  double newHeadWorld[3];
  for (int i = 0; i < 3; ++i)
  {
    newHeadWorld[i] =
      orbit.WorldPivot[i] + orbit.Radius * (cosElev * newHoriz[i] + sinElev * orbit.WorldUp[i]);
  }

  double xAxis[3];
  vtkMath::Cross(newViewDir, orbit.WorldUp, xAxis);
  vtkMath::Normalize(xAxis);
  const double zAxis[3] = { -newViewDir[0], -newViewDir[1], -newViewDir[2] };

  vtkNew<vtkMatrix4x4> result;
  result->Identity();
  for (int row = 0; row < 3; ++row)
  {
    result->SetElement(row, 0, orbit.BaseScale * xAxis[row]);
    result->SetElement(row, 1, orbit.BaseScale * orbit.WorldUp[row]);
    result->SetElement(row, 2, orbit.BaseScale * zAxis[row]);
    const double rotHead = orbit.BaseScale *
      (orbit.BaseHeadPhysical[0] * xAxis[row] + orbit.BaseHeadPhysical[1] * orbit.WorldUp[row] +
        orbit.BaseHeadPhysical[2] * zAxis[row]);
    result->SetElement(row, 3, newHeadWorld[row] - rotHead);
  }

  this->SetPhysicalToWorldMatrix(result);

  if (vtkVRModel* mod = renderWindow->GetModelForDevice(orbit.Device))
  {
    vtkNew<vtkMatrix4x4> devToWorld;
    if (renderWindow->GetDeviceToWorldMatrixForDevice(orbit.Device, devToWorld))
    {
      const double currPos[3] = {
        devToWorld->GetElement(0, 3),
        devToWorld->GetElement(1, 3),
        devToWorld->GetElement(2, 3),
      };
      mod->SetShowRay(true);
      mod->SetRayLength(std::sqrt(vtkMath::Distance2BetweenPoints(currPos, orbit.WorldPivot)));
      mod->SetRayColor(0.2, 0.85, 1.0);
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::EndOrbit()
{
  auto& orbit = this->Internals->Orbit;
  const vtkEventDataDevice prevDevice = orbit.Device;
  orbit.Active = false;
  orbit.Device = vtkEventDataDevice::Unknown;
  orbit.StickY = 0.0;

  this->HideOrbitPivot();

  if (prevDevice != vtkEventDataDevice::Unknown && this->Renderer &&
    this->Renderer->GetActiveCamera())
  {
    if (auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
    {
      if (vtkVRModel* mod = renderWindow->GetModelForDevice(prevDevice))
      {
        mod->SetRayLength(this->Renderer->GetActiveCamera()->GetClippingRange()[1]);
        mod->SetRayColor(1.0, 0.0, 0.0);
      }
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ShowOrbitPivot(const double pivot[3], double radius)
{
  if (!this->Renderer)
  {
    return;
  }

  if (!this->Internals->OrbitPivotActor)
  {
    this->Internals->OrbitPivotSphere = vtkSmartPointer<vtkSphereSource>::New();
    this->Internals->OrbitPivotSphere->SetThetaResolution(16);
    this->Internals->OrbitPivotSphere->SetPhiResolution(16);

    vtkNew<vtkPolyDataMapper> mapper;
    mapper->SetInputConnection(this->Internals->OrbitPivotSphere->GetOutputPort());

    this->Internals->OrbitPivotActor = vtkSmartPointer<vtkActor>::New();
    this->Internals->OrbitPivotActor->SetMapper(mapper);
    this->Internals->OrbitPivotActor->PickableOff();
    this->Internals->OrbitPivotActor->DragableOff();
    this->Internals->OrbitPivotActor->SetUseBounds(false);
    this->Internals->OrbitPivotActor->GetProperty()->SetColor(0.2, 0.85, 1.0);
    this->Internals->OrbitPivotActor->GetProperty()->SetAmbient(1.0);
    this->Internals->OrbitPivotActor->GetProperty()->SetDiffuse(0.0);
    this->Internals->OrbitPivotActor->GetProperty()->SetOpacity(0.85);
  }

  this->Internals->OrbitPivotSphere->SetCenter(const_cast<double*>(pivot));
  this->Internals->OrbitPivotSphere->SetRadius(std::max(1e-5, radius));
  if (!this->Renderer->HasViewProp(this->Internals->OrbitPivotActor))
  {
    this->Renderer->AddActor(this->Internals->OrbitPivotActor);
  }
  this->Internals->OrbitPivotActor->VisibilityOn();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::HideOrbitPivot()
{
  if (this->Internals->OrbitPivotActor)
  {
    this->Internals->OrbitPivotActor->VisibilityOff();
    if (this->Renderer && this->Renderer->HasViewProp(this->Internals->OrbitPivotActor))
    {
      this->Renderer->RemoveActor(this->Internals->OrbitPivotActor);
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::DestroyOrbitPivot()
{
  if (this->Internals->OrbitPivotActor)
  {
    if (this->Renderer && this->Renderer->HasViewProp(this->Internals->OrbitPivotActor))
    {
      this->Renderer->RemoveActor(this->Internals->OrbitPivotActor);
    }
    if (this->Internals->RenderWindow)
    {
      this->Internals->OrbitPivotActor->ReleaseGraphicsResources(this->Internals->RenderWindow);
    }
    this->Internals->OrbitPivotActor = nullptr;
    this->Internals->OrbitPivotSphere = nullptr;
  }
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::HandleMenuSliderSelect(vtkEventDataDevice3D* edd)
{
  if (!edd)
  {
    return false;
  }

  auto& drag = this->Internals->SliderDrag;
  if (edd->GetAction() == vtkEventDataAction::Release)
  {
    if (!drag.Active || edd->GetDevice() != drag.Device)
    {
      return false;
    }
    this->UpdateMenuSliderDrag(edd);
    this->EndMenuSliderDrag();
    return true;
  }

  if (edd->GetAction() != vtkEventDataAction::Press ||
    !this->Internals->QWidgetWidget->GetEnabled() ||
    edd->GetDevice() != vtkEventDataDevice::RightController || !this->XRInterfaceControls)
  {
    return false;
  }

  QPointF widgetCoords;
  bool insidePanel = false;
  auto* panel = this->Internals->QWidgetWidget->GetQWidgetRepresentation();
  if (!ComputePanelWidgetCoords(panel, edd, widgetCoords, insidePanel) || !insidePanel)
  {
    return false;
  }

  const QPoint hitPt = widgetCoords.toPoint();
  QSlider* slider = nullptr;
  for (int dy : { 0, -6, 6 })
  {
    QWidget* child = this->XRInterfaceControls->childAt(hitPt + QPoint(0, dy));
    slider = qobject_cast<QSlider*>(child);
    if (slider)
    {
      break;
    }
  }
  if (!slider || !slider->isVisible() || !slider->isEnabled())
  {
    return false;
  }

  drag.Active = true;
  drag.Device = edd->GetDevice();
  drag.Slider = slider;
  slider->setSliderDown(true);
  UpdateSliderFromPanelCoords(slider, this->XRInterfaceControls, widgetCoords);
  return true;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::UpdateMenuSliderDrag(vtkEventDataDevice3D* edd)
{
  auto& drag = this->Internals->SliderDrag;
  if (!drag.Active || !edd || edd->GetDevice() != drag.Device)
  {
    return false;
  }

  if (!this->Internals->QWidgetWidget->GetEnabled() || !this->XRInterfaceControls ||
    !drag.Slider || !drag.Slider->isVisible() || !drag.Slider->isEnabled())
  {
    this->EndMenuSliderDrag();
    return false;
  }

  QPointF widgetCoords;
  bool insidePanel = false;
  auto* panel = this->Internals->QWidgetWidget->GetQWidgetRepresentation();
  if (ComputePanelWidgetCoords(panel, edd, widgetCoords, insidePanel))
  {
    UpdateSliderFromPanelCoords(drag.Slider, this->XRInterfaceControls, widgetCoords);
  }

  if (auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
  {
    if (vtkVRModel* mod = renderWindow->GetModelForDevice(drag.Device))
    {
      mod->SetShowRay(true);
      if (this->Renderer && this->Renderer->GetActiveCamera())
      {
        mod->SetRayLength(this->Renderer->GetActiveCamera()->GetClippingRange()[1]);
      }
      mod->SetRayColor(0.0, 0.0, 1.0);
    }
  }
  return true;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::EndMenuSliderDrag()
{
  auto& drag = this->Internals->SliderDrag;
  if (drag.Slider)
  {
    drag.Slider->setSliderDown(false);
  }
  drag = {};
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::HandleFlyMovement(vtkEventDataDevice3D* edd)
{
  if (!edd)
  {
    return false;
  }

  auto& fly = this->Internals->Fly;
  if (edd->GetAction() == vtkEventDataAction::Release)
  {
    fly.Stick[0] = 0.0;
    fly.Stick[1] = 0.0;
    fly.Active = (fly.ElevationStick != 0.0);
    return true;
  }
  if (edd->GetAction() == vtkEventDataAction::Press)
  {
    if (!fly.Active)
    {
      fly.LastUpdateTime = vtkTimerLog::GetUniversalTime();
    }
    return true;
  }
  if (!IsThumbstick(edd))
  {
    return false;
  }

  const double* stick = edd->GetTrackPadPosition();
  fly.Stick[0] = ApplyDeadZone(stick[0]);
  fly.Stick[1] = ApplyDeadZone(stick[1]);

  const double now = vtkTimerLog::GetUniversalTime();
  const bool wasActive = fly.Active;
  fly.Active = (fly.Stick[0] != 0.0 || fly.Stick[1] != 0.0 || fly.ElevationStick != 0.0);
  if (!wasActive && fly.Active)
  {
    fly.LastUpdateTime = now;
  }
  fly.Device = edd->GetDevice();
  if (fly.Active)
  {
    this->UpdateFlyMovement();
  }
  return true;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::HandleFlyElevation(vtkEventDataDevice3D* edd)
{
  if (!edd)
  {
    return false;
  }

  auto& fly = this->Internals->Fly;
  if (edd->GetAction() == vtkEventDataAction::Release)
  {
    fly.ElevationStick = 0.0;
    fly.Active = (fly.Stick[0] != 0.0 || fly.Stick[1] != 0.0);
    return true;
  }
  if (edd->GetAction() == vtkEventDataAction::Press)
  {
    if (!fly.Active)
    {
      fly.LastUpdateTime = vtkTimerLog::GetUniversalTime();
    }
    return true;
  }
  if (!IsThumbstick(edd))
  {
    return false;
  }

  const double* stick = edd->GetTrackPadPosition();
  double elev = ApplyDeadZone(stick[1]);
  if (std::abs(stick[0]) >= 0.7 && std::abs(stick[0]) >= std::abs(stick[1]))
  {
    // Suppress vertical drift during horizontal snap turns
    elev = 0.0;
  }
  fly.ElevationStick = elev;

  const double now = vtkTimerLog::GetUniversalTime();
  const bool wasActive = fly.Active;
  fly.Active = (fly.Stick[0] != 0.0 || fly.Stick[1] != 0.0 || fly.ElevationStick != 0.0);
  if (!wasActive && fly.Active)
  {
    fly.LastUpdateTime = now;
  }
  if (fly.Active)
  {
    this->UpdateFlyMovement();
  }
  return true;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::UpdateFlyMovement()
{
  auto& fly = this->Internals->Fly;
  if (!fly.Active)
  {
    return;
  }

  auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  auto* style = this->Internals->Interactor
    ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
    : nullptr;
  if (!renderWindow || !style || !this->Renderer)
  {
    return;
  }

  const double now = vtkTimerLog::GetUniversalTime();
  const double elapsed = std::clamp(now - fly.LastUpdateTime, 0.0, 0.1);
  fly.LastUpdateTime = now;
  if (elapsed <= 0.0)
  {
    return;
  }

  double forward[3] = { 0.0, 0.0, -1.0 };
  if (this->Internals->HasHeadsetDirection)
  {
    std::copy(this->Internals->HeadsetWorldDirection,
      this->Internals->HeadsetWorldDirection + 3, forward);
  }
  else
  {
    this->Renderer->GetActiveCamera()->GetDirectionOfProjection(forward);
  }
  if (vtkMath::Normalize(forward) == 0.0)
  {
    return;
  }

  double up[3];
  double* physUp = renderWindow->GetPhysicalViewUp();
  std::copy(physUp, physUp + 3, up);
  if (vtkMath::Normalize(up) == 0.0)
  {
    up[0] = 0.0;
    up[1] = 1.0;
    up[2] = 0.0;
  }

  double right[3];
  vtkMath::Cross(forward, up, right);
  if (vtkMath::Normalize(right) < 1e-4)
  {
    double* dop = renderWindow->GetPhysicalViewDirection();
    vtkMath::Cross(dop, up, right);
    vtkMath::Normalize(right);
  }

  const double speed = style->GetDollyPhysicalSpeed() * renderWindow->GetPhysicalScale() * elapsed;
  double* trans = renderWindow->GetPhysicalTranslation();
  double newTrans[3];
  for (int i = 0; i < 3; ++i)
  {
    const double moveWorld =
      (fly.Stick[1] * forward[i] + fly.Stick[0] * right[i] + fly.ElevationStick * up[i]) * speed;
    newTrans[i] = trans[i] - moveWorld;
  }
  renderWindow->SetPhysicalTranslation(newTrans);
  this->UpdateClippingRange();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::StopFlyMovement()
{
  auto& fly = this->Internals->Fly;
  fly.Active = false;
  fly.Device = vtkEventDataDevice::Unknown;
  fly.Stick[0] = 0.0;
  fly.Stick[1] = 0.0;
  fly.ElevationStick = 0.0;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::StartPropGrab(vtkEventDataDevice3D* edd, bool allowNearGrab)
{
  auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  if (!renderWindow || !this->Renderer || !edd)
  {
    return false;
  }

  const int devIdx = static_cast<int>(edd->GetDevice());
  if (devIdx < 0 || devIdx >= vtkEventDataNumberOfDevices)
  {
    return false;
  }

  double wpos[3];
  double wdir[3];
  double wori[4];
  edd->GetWorldPosition(wpos);
  edd->GetWorldDirection(wdir);
  edd->GetWorldOrientation(wori);
  if (vtkMath::Normalize(wdir) == 0.0)
  {
    return false;
  }

  std::vector<vtkProp3D*> candidates;
  vtkCollectionSimpleIterator pit;
  vtkProp* rawProp = nullptr;
  for (this->AddedProps->InitTraversal(pit); (rawProp = this->AddedProps->GetNextProp(pit));)
  {
    auto* prop3d = vtkProp3D::SafeDownCast(rawProp);
    if (prop3d && prop3d->GetVisibility() && prop3d->GetPickable() && prop3d->GetDragable())
    {
      candidates.push_back(prop3d);
    }
  }
  if (candidates.empty())
  {
    return false;
  }

  const double physicalScale = std::max(1e-6, renderWindow->GetPhysicalScale());
  vtkProp3D* pickedProp = nullptr;
  bool isRayGrab = true;
  double attachPoint[3] = { wpos[0], wpos[1], wpos[2] };
  double anchorDistance = 0.0;

  if (allowNearGrab)
  {
    const double margin = 0.03 * physicalScale;
    double bestDist2 = std::numeric_limits<double>::max();
    for (vtkProp3D* prop3d : candidates)
    {
      const double* bnds = prop3d->GetBounds();
      if (!bnds || !vtkMath::AreBoundsInitialized(bnds))
      {
        continue;
      }
      if (wpos[0] >= bnds[0] - margin && wpos[0] <= bnds[1] + margin &&
        wpos[1] >= bnds[2] - margin && wpos[1] <= bnds[3] + margin &&
        wpos[2] >= bnds[4] - margin && wpos[2] <= bnds[5] + margin)
      {
        const double center[3] = {
          0.5 * (bnds[0] + bnds[1]),
          0.5 * (bnds[2] + bnds[3]),
          0.5 * (bnds[4] + bnds[5]),
        };
        const double dist2 = vtkMath::Distance2BetweenPoints(wpos, center);
        if (dist2 < bestDist2)
        {
          bestDist2 = dist2;
          pickedProp = prop3d;
        }
      }
    }
    if (pickedProp)
    {
      isRayGrab = false;
      anchorDistance = 0.0;
    }
  }

  if (!pickedProp)
  {
    vtkNew<vtkCellPicker> picker;
    picker->PickFromListOn();
    picker->SetTolerance(ScalePickToleranceForClippingRange(this->Renderer, 0.01));
    for (vtkProp3D* prop3d : candidates)
    {
      picker->AddPickList(prop3d);
    }
    if (!picker->Pick3DRay(wpos, wori, this->Renderer))
    {
      return false;
    }

    if (picker->GetPath() && picker->GetPath()->GetFirstNode())
    {
      pickedProp = vtkProp3D::SafeDownCast(picker->GetPath()->GetFirstNode()->GetViewProp());
    }
    if (!pickedProp)
    {
      pickedProp = vtkProp3D::SafeDownCast(picker->GetViewProp());
    }
    if (!pickedProp || !pickedProp->GetDragable())
    {
      return false;
    }

    picker->GetPickPosition(attachPoint);
    double toHit[3];
    vtkMath::Subtract(attachPoint, wpos, toHit);
    anchorDistance = std::max(0.05 * physicalScale, vtkMath::Dot(toHit, wdir));
    isRayGrab = true;
  }

  // Hand off cleanly if the other controller was already holding this prop.
  for (int i = 0; i < vtkEventDataNumberOfDevices; ++i)
  {
    if (i != devIdx && this->Internals->PropGrabs[i].Active &&
      this->Internals->PropGrabs[i].Prop == pickedProp)
    {
      this->Internals->PropGrabs[i] = {};
    }
  }

  this->StopFlyMovement();

  vtkNew<vtkMatrix4x4> attachMat;
  vtkMatrix4x4::MatrixFromRotation(wori[0], wori[1], wori[2], wori[3], attachMat);
  attachMat->SetElement(0, 3, attachPoint[0]);
  attachMat->SetElement(1, 3, attachPoint[1]);
  attachMat->SetElement(2, 3, attachPoint[2]);

  vtkNew<vtkMatrix4x4> invAttach;
  vtkMatrix4x4::Invert(attachMat, invAttach);

  vtkNew<vtkMatrix4x4> basePropMatrix;
  pickedProp->GetModelToWorldMatrix(basePropMatrix);

  auto& grab = this->Internals->PropGrabs[devIdx];
  grab = {};
  grab.Active = true;
  grab.IsRayGrab = isRayGrab;
  grab.Prop = pickedProp;
  grab.AnchorDistance = anchorDistance;
  grab.AnchorYawRadians = 0.0;
  grab.LastAnchorTime = vtkTimerLog::GetUniversalTime();
  std::copy(wpos, wpos + 3, grab.LastWorldPosition);
  std::copy(wdir, wdir + 3, grab.LastWorldDirection);
  std::copy(wori, wori + 4, grab.LastWorldOrientation);
  vtkMatrix4x4::Multiply4x4(invAttach, basePropMatrix, grab.BasePropToAttach);
  return true;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::UpdatePropGrab(vtkEventDataDevice3D* edd)
{
  if (!edd)
  {
    return false;
  }

  const int devIdx = static_cast<int>(edd->GetDevice());
  if (devIdx < 0 || devIdx >= vtkEventDataNumberOfDevices)
  {
    return false;
  }

  auto& grab = this->Internals->PropGrabs[devIdx];
  if (!grab.Active)
  {
    return false;
  }
  if (!grab.Prop)
  {
    grab = {};
    return false;
  }

  auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  double physicalScale = renderWindow ? std::max(1e-6, renderWindow->GetPhysicalScale()) : 1.0;
  double worldUp[3] = { 0.0, 1.0, 0.0 };
  if (renderWindow)
  {
    double* vup = renderWindow->GetPhysicalViewUp();
    if (vup)
    {
      std::copy(vup, vup + 3, worldUp);
      if (vtkMath::Normalize(worldUp) == 0.0)
      {
        worldUp[1] = 1.0;
      }
    }
  }

  // Advance continuous thumbstick anchor adjustments each frame.
  const double now = vtkTimerLog::GetUniversalTime();
  const double elapsed =
    grab.LastAnchorTime > 0.0 ? std::clamp(now - grab.LastAnchorTime, 0.0, 0.1) : 0.0;
  grab.LastAnchorTime = now;
  if (elapsed > 0.0)
  {
    if (grab.Stick[1] != 0.0)
    {
      const double stepScale = std::max(0.35 * physicalScale, grab.AnchorDistance);
      grab.AnchorDistance =
        std::max(0.0, grab.AnchorDistance + grab.Stick[1] * stepScale * 1.5 * elapsed);
    }
    if (grab.Stick[0] != 0.0)
    {
      grab.AnchorYawRadians += -grab.Stick[0] * vtkMath::RadiansFromDegrees(120.0) * elapsed;
    }
  }

  double wpos[3];
  double wdir[3];
  double wori[4];
  edd->GetWorldPosition(wpos);
  edd->GetWorldDirection(wdir);
  edd->GetWorldOrientation(wori);
  if (vtkMath::Normalize(wdir) > 0.0)
  {
    std::copy(wpos, wpos + 3, grab.LastWorldPosition);
    std::copy(wdir, wdir + 3, grab.LastWorldDirection);
    std::copy(wori, wori + 4, grab.LastWorldOrientation);
  }
  else
  {
    std::copy(grab.LastWorldPosition, grab.LastWorldPosition + 3, wpos);
    std::copy(grab.LastWorldDirection, grab.LastWorldDirection + 3, wdir);
    std::copy(grab.LastWorldOrientation, grab.LastWorldOrientation + 4, wori);
  }

  const double attachPos[3] = {
    wpos[0] + grab.AnchorDistance * wdir[0],
    wpos[1] + grab.AnchorDistance * wdir[1],
    wpos[2] + grab.AnchorDistance * wdir[2],
  };

  vtkNew<vtkMatrix4x4> attachMat;
  vtkMatrix4x4::MatrixFromRotation(wori[0], wori[1], wori[2], wori[3], attachMat);
  if (grab.AnchorYawRadians != 0.0)
  {
    vtkNew<vtkMatrix4x4> yawMat;
    vtkMatrix4x4::MatrixFromRotation(vtkMath::DegreesFromRadians(grab.AnchorYawRadians),
      worldUp[0], worldUp[1], worldUp[2], yawMat);
    vtkNew<vtkMatrix4x4> rotated;
    vtkMatrix4x4::Multiply4x4(yawMat, attachMat, rotated);
    attachMat->DeepCopy(rotated);
  }
  attachMat->SetElement(0, 3, attachPos[0]);
  attachMat->SetElement(1, 3, attachPos[1]);
  attachMat->SetElement(2, 3, attachPos[2]);

  vtkNew<vtkMatrix4x4> newModelToWorld;
  vtkMatrix4x4::Multiply4x4(attachMat, grab.BasePropToAttach, newModelToWorld);
  grab.Prop->SetPropertiesFromModelToWorldMatrix(newModelToWorld);

  if (this->Renderer)
  {
    this->UpdateClippingRange();
  }
  return true;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::AdjustPropGrabAnchor(vtkEventDataDevice3D* edd)
{
  if (!edd)
  {
    return false;
  }

  const int devIdx = static_cast<int>(edd->GetDevice());
  if (devIdx < 0 || devIdx >= vtkEventDataNumberOfDevices)
  {
    return false;
  }

  auto& grab = this->Internals->PropGrabs[devIdx];
  if (!grab.Active)
  {
    return false;
  }

  const double now = vtkTimerLog::GetUniversalTime();
  if (edd->GetAction() == vtkEventDataAction::Press)
  {
    grab.LastAnchorTime = now;
    return true;
  }
  if (edd->GetAction() == vtkEventDataAction::Release)
  {
    grab.Stick[0] = 0.0;
    grab.Stick[1] = 0.0;
    grab.LastAnchorTime = 0.0;
    return true;
  }
  if (!IsThumbstick(edd))
  {
    return true;
  }

  const double* stick = edd->GetTrackPadPosition();
  grab.Stick[0] = ApplyDeadZone(stick[0]);
  grab.Stick[1] = ApplyDeadZone(stick[1]);
  if (grab.LastAnchorTime == 0.0)
  {
    grab.LastAnchorTime = now;
  }
  this->UpdatePropGrab(edd);
  return true;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::EndPropGrab(vtkEventDataDevice device)
{
  const int devIdx = static_cast<int>(device);
  if (devIdx < 0 || devIdx >= vtkEventDataNumberOfDevices)
  {
    return;
  }

  const bool wasActive = this->Internals->PropGrabs[devIdx].Active;
  this->Internals->PropGrabs[devIdx] = {};
  if (wasActive && this->XRInterfaceControls)
  {
    this->XRInterfaceControls->UpdateXRWidgets();
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::EndAllPropGrabs()
{
  bool anyActive = false;
  for (auto& grab : this->Internals->PropGrabs)
  {
    if (grab.Active)
    {
      anyActive = true;
    }
    grab = {};
  }
  if (anyActive && this->XRInterfaceControls)
  {
    this->XRInterfaceControls->UpdateXRWidgets();
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SetShowFloor(bool show)
{
  this->Internals->ShowFloor = show;
  if (!this->Renderer)
  {
    return;
  }

  if (show)
  {
    const bool createdNow = this->Internals->WorldFloorActor == nullptr;
    if (createdNow)
    {
      vtkNew<vtkPlaneSource> plane;
      plane->SetOrigin(-10.0, 0.0, -10.0);
      plane->SetPoint1(10.0, 0.0, -10.0);
      plane->SetPoint2(-10.0, 0.0, 10.0);

      vtkNew<vtkImageData> grid;
      grid->SetDimensions(512, 512, 1);
      grid->AllocateScalars(VTK_UNSIGNED_CHAR, 4);
      constexpr int divSize = 16; // 32 grid divisions across the floor
      for (int y = 0; y < 512; ++y)
      {
        auto* row = static_cast<unsigned char*>(grid->GetScalarPointer(0, y, 0));
        const bool yLine = (y % divSize) == 0;
        for (int x = 0; x < 512; ++x)
        {
          const bool isLine = yLine || (x % divSize) == 0;
          const unsigned char c = isLine ? 225 : 255;
          row[4 * x + 0] = c;
          row[4 * x + 1] = c;
          row[4 * x + 2] = c;
          row[4 * x + 3] = 255;
        }
      }

      vtkNew<vtkTexture> texture;
      texture->SetInputData(grid);

      vtkNew<vtkPolyDataMapper> mapper;
      mapper->SetInputConnection(plane->GetOutputPort());
      mapper->RemoveAllClippingPlanes();

      vtkNew<vtkTransform> floorTransform;
      floorTransform->Identity();

      this->Internals->WorldFloorActor = vtkSmartPointer<vtkActor>::New();
      this->Internals->WorldFloorActor->SetMapper(mapper);
      this->Internals->WorldFloorActor->SetTexture(texture);
      this->Internals->WorldFloorActor->PickableOff();
      this->Internals->WorldFloorActor->SetUseBounds(false);
      this->Internals->WorldFloorActor->SetUserTransform(floorTransform);
      this->UpdateWorldFloor();
    }

    if (!this->Renderer->HasViewProp(this->Internals->WorldFloorActor))
    {
      this->Renderer->AddActor(this->Internals->WorldFloorActor);
    }
  }
  else if (this->Internals->WorldFloorActor &&
    this->Renderer->HasViewProp(this->Internals->WorldFloorActor))
  {
    this->Renderer->RemoveActor(this->Internals->WorldFloorActor);
  }
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::GetShowFloor() const
{
  return this->Internals->ShowFloor;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::UpdateWorldFloor()
{
  auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  if (!renderWindow || !this->Internals->WorldFloorActor)
  {
    return;
  }

  vtkNew<vtkMatrix4x4> mat;
  renderWindow->GetPhysicalToWorldMatrix(mat);
  if (auto* tf = vtkTransform::SafeDownCast(this->Internals->WorldFloorActor->GetUserTransform()))
  {
    tf->SetMatrix(mat);
  }
  if (auto* mapper = this->Internals->WorldFloorActor->GetMapper())
  {
    mapper->RemoveAllClippingPlanes();
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::DestroyWorldFloor()
{
  if (this->Internals->WorldFloorActor)
  {
    if (this->Renderer && this->Renderer->HasViewProp(this->Internals->WorldFloorActor))
    {
      this->Renderer->RemoveActor(this->Internals->WorldFloorActor);
    }
    if (this->Internals->RenderWindow)
    {
      this->Internals->WorldFloorActor->ReleaseGraphicsResources(this->Internals->RenderWindow);
    }
    this->Internals->WorldFloorActor = nullptr;
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::HandleSnapTurn(vtkEventDataDevice3D* edd)
{
  auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  const int deviceIndex = static_cast<int>(edd->GetDevice());
  if (!renderWindow || deviceIndex < 0 || deviceIndex >= vtkEventDataNumberOfDevices)
  {
    return;
  }

  bool& latched = this->Internals->SnapTurnLatched[deviceIndex];
  if (edd->GetAction() == vtkEventDataAction::Release)
  {
    latched = false;
    return;
  }
  if (edd->GetAction() == vtkEventDataAction::Press || !IsThumbstick(edd))
  {
    // Press comes from touching the stick and carries no position
    return;
  }

  const double* stick = edd->GetTrackPadPosition();
  if (std::abs(stick[0]) < 0.25)
  {
    latched = false;
    return;
  }
  if (latched || std::abs(stick[0]) < 0.7 || std::abs(stick[0]) < std::abs(stick[1]))
  {
    return;
  }
  latched = true;

  // Rotate the viewer around the vertical axis through the headset
  double head[3] = { 0.0, 0.0, 0.0 };
  GetHeadPhysicalPosition(renderWindow, head);
  vtkNew<vtkTransform> turn;
  turn->Translate(head[0], 0.0, head[2]);
  turn->RotateY(stick[0] > 0.0 ? -SnapTurnAngle : SnapTurnAngle);
  turn->Translate(-head[0], 0.0, -head[2]);

  vtkNew<vtkMatrix4x4> current;
  renderWindow->GetPhysicalToWorldMatrix(current);
  vtkNew<vtkMatrix4x4> result;
  vtkMatrix4x4::Multiply4x4(current, turn->GetMatrix(), result);
  this->SetPhysicalToWorldMatrix(result);
}

//----------------------------------------------------------------------------
namespace
{
template <typename T>
void addVectorAttribute(vtkPVXMLElement* el, const char* name, T* data, int count)
{
  std::ostringstream o;
  for (int i = 0; i < count; ++i)
  {
    if (i)
    {
      o << " ";
    }
    o << vtk::to_string(data[i]);
  }
  el->AddAttribute(name, o.str().c_str());
}
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::HandleDeleteEvent(vtkObject* caller)
{
  vtkSMProxy* proxy = vtkSMProxy::SafeDownCast(caller);
  if (!proxy)
  {
    return;
  }

  // remove the proxy from all visibility lists
  for (auto& loc : this->Internals->Locations)
  {
    for (auto it = loc.Visibility.begin(); it != loc.Visibility.end();)
    {
      if (it->first == proxy)
      {
        it = loc.Visibility.erase(it);
      }
      else
      {
        ++it;
      }
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SaveState(vtkPVXMLElement* root)
{
  root->AddAttribute("PluginVersion", "1.2");

  // save the locations
  vtkNew<vtkPVXMLElement> e;
  e->SetName("Locations");
  for (std::size_t i = 0; i < this->Internals->Locations.size(); ++i)
  {
    auto& loc = this->Internals->Locations[i];

    vtkVRCamera::Pose& pose = *loc.Pose;
    vtkNew<vtkPVXMLElement> locel;
    locel->SetName("Location");
    locel->AddAttribute("PoseNumber", static_cast<int>(i));

    // camera pose
    {
      vtkNew<vtkPVXMLElement> el;
      el->SetName("CameraPose");
      el->AddAttribute("PoseNumber", static_cast<int>(i));
      addVectorAttribute(el, "Position", pose.Position, 3);
      el->AddAttribute("Distance", pose.Distance, 20);
      el->AddAttribute("MotionFactor", pose.MotionFactor, 20);
      addVectorAttribute(el, "Translation", pose.Translation, 3);
      addVectorAttribute(el, "InitialViewUp", pose.PhysicalViewUp, 3);
      addVectorAttribute(el, "InitialViewDirection", pose.PhysicalViewDirection, 3);
      addVectorAttribute(el, "ViewDirection", pose.ViewDirection, 3);
      locel->AddNestedElement(el);
    }

    locel->AddAttribute("NavigationPanel", loc.NavigationPanelVisibility);

    { // regular crops
      vtkNew<vtkPVXMLElement> el;
      el->SetName("CropPlanes");
      for (auto cps : loc.CropPlaneStates)
      {
        vtkNew<vtkPVXMLElement> child;
        child->SetName("Crop");
        child->AddAttribute("origin0", cps.first[0], 20);
        child->AddAttribute("origin1", cps.first[1], 20);
        child->AddAttribute("origin2", cps.first[2], 20);
        child->AddAttribute("normal0", cps.second[0], 20);
        child->AddAttribute("normal1", cps.second[1], 20);
        child->AddAttribute("normal2", cps.second[2], 20);
        el->AddNestedElement(child);
      }
      locel->AddNestedElement(el);
    }

    { // thick crops
      vtkNew<vtkPVXMLElement> el;
      el->SetName("ThickCrops");
      for (auto t : loc.ThickCropStates)
      {
        vtkNew<vtkPVXMLElement> child;
        child->SetName("Crop");
        for (int j = 0; j < 16; ++j)
        {
          std::ostringstream o;
          o << "transform" << j;
          child->AddAttribute(o.str().c_str(), t[j]);
        }
        el->AddNestedElement(child);
      }
      locel->AddNestedElement(el);
    }

    // save the visibility information
    {
      vtkNew<vtkPVXMLElement> el;
      el->SetName("Visibility");
      for (auto vdi : loc.Visibility)
      {
        vtkNew<vtkPVXMLElement> gchild;
        gchild->SetName("RepVisibility");
        gchild->AddAttribute("id", vdi.first->GetGlobalID());
        gchild->AddAttribute("visibility", vdi.second);
        el->AddNestedElement(gchild);
      }
      locel->AddNestedElement(el);
    }

    e->AddNestedElement(locel);
  }
  root->AddNestedElement(e);

  root->AddAttribute("CropSnapping", this->Widgets->GetCropSnapping() ? 1 : 0);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::LoadState(vtkPVXMLElement* e, vtkSMProxyLocator* locator)
{
  this->Internals->Locations.clear();

  double version = -1.0;
  e->GetScalarAttribute("PluginVersion", &version);

  if (version < 1.1)
  {
    vtkErrorMacro("State file too old for XRInterface Plugin to load.");
    return;
  }

  if (version > 1.2)
  {
    vtkErrorMacro("State file too recent for XRInterface Plugin to load.");
    return;
  }

  // new style 1.2 or later
  vtkPVXMLElement* locels = e->FindNestedElementByName("Locations");
  if (locels)
  {
    int numnest = locels->GetNumberOfNestedElements();
    this->Internals->Locations.resize(numnest);
    for (int li = 0; li < numnest; ++li)
    {
      vtkPVXMLElement* locel = locels->GetNestedElement(li);
      int poseNum = 0;
      locel->GetScalarAttribute("PoseNumber", &poseNum);

      vtkPVXRInterfaceHelperLocation& loc = this->Internals->Locations[poseNum];

      vtkPVXMLElement* child = locel->FindNestedElementByName("CameraPose");
      if (child)
      {
        auto& pose = *loc.Pose;
        child->GetVectorAttribute("Position", 3, pose.Position);
        child->GetScalarAttribute("Distance", &pose.Distance);
        child->GetScalarAttribute("MotionFactor", &pose.MotionFactor);
        child->GetVectorAttribute("Translation", 3, pose.Translation);
        child->GetVectorAttribute("InitialViewUp", 3, pose.PhysicalViewUp);
        child->GetVectorAttribute("InitialViewDirection", 3, pose.PhysicalViewDirection);
        child->GetVectorAttribute("ViewDirection", 3, pose.ViewDirection);
      }

      child = locel->FindNestedElementByName("Visibility");
      if (child)
      {
        int numnest2 = child->GetNumberOfNestedElements();
        for (int i = 0; i < numnest2; ++i)
        {
          vtkPVXMLElement* gchild = child->GetNestedElement(i);
          int id = 0;
          gchild->GetScalarAttribute("id", &id);
          int vis;
          gchild->GetScalarAttribute("visibility", &vis);
          vtkSMProxy* proxy = locator->LocateProxy(id);
          if (!proxy)
          {
            vtkErrorMacro("unable to lookup proxy for id " << id);
          }
          else
          {
            loc.Visibility[proxy] = (vis != 0 ? true : false);
            proxy->AddObserver(
              vtkCommand::DeleteEvent, this, &vtkPVXRInterfaceHelper::EventCallback);
          }
        }
      }

      // load crops
      child = locel->FindNestedElementByName("CropPlanes");
      if (child)
      {
        int numnest2 = child->GetNumberOfNestedElements();
        for (int i = 0; i < numnest2; ++i)
        {
          vtkPVXMLElement* gchild = child->GetNestedElement(i);
          std::array<double, 3> origin;
          std::array<double, 3> normal;
          gchild->GetScalarAttribute("origin0", origin.data());
          gchild->GetScalarAttribute("origin1", origin.data() + 1);
          gchild->GetScalarAttribute("origin2", origin.data() + 2);
          gchild->GetScalarAttribute("normal0", normal.data());
          gchild->GetScalarAttribute("normal1", normal.data() + 1);
          gchild->GetScalarAttribute("normal2", normal.data() + 2);
          loc.CropPlaneStates.emplace_back(origin, normal);
        }
      }

      // load thick crops
      child = locel->FindNestedElementByName("ThickCrops");
      if (child)
      {
        int numnest2 = child->GetNumberOfNestedElements();
        for (int i = 0; i < numnest2; ++i)
        {
          std::array<double, 16> tform;
          vtkPVXMLElement* gchild = child->GetNestedElement(i);
          for (int j = 0; j < 16; ++j)
          {
            std::ostringstream o;
            o << "transform" << j;
            gchild->GetScalarAttribute(o.str().c_str(), tform.data() + j);
          }
          loc.ThickCropStates.push_back(tform);
        }
      }

      locel->GetScalarAttribute("NavigationPanel", &loc.NavigationPanelVisibility);
    }

    // if we are in VR then applyState
    if (this->Internals->Interactor)
    {
      this->ApplyState();
    }

    return;
  }

  // old style XML 1.1
  // load the camera poses and create a location per pose
  {
    vtkPVXMLElement* e2 = e->FindNestedElementByName("CameraPoses");
    if (e2)
    {
      int numnest = e2->GetNumberOfNestedElements();
      for (int i = 0; i < numnest; ++i)
      {
        vtkPVXMLElement* child = e2->GetNestedElement(i);
        int poseNum = 0;
        child->GetScalarAttribute("PoseNumber", &poseNum);

        vtkPVXRInterfaceHelperLocation& loc = this->Internals->Locations[poseNum];
        auto& pose = *loc.Pose;

        child->GetVectorAttribute("Position", 3, pose.Position);
        child->GetScalarAttribute("Distance", &pose.Distance);
        child->GetScalarAttribute("MotionFactor", &pose.MotionFactor);
        child->GetVectorAttribute("Translation", 3, pose.Translation);
        child->GetVectorAttribute("InitialViewUp", 3, pose.PhysicalViewUp);
        child->GetVectorAttribute("InitialViewDirection", 3, pose.PhysicalViewDirection);
        child->GetVectorAttribute("ViewDirection", 3, pose.ViewDirection);
      }
    }
  }

  // load the visibility information
  {
    vtkPVXMLElement* e2 = e->FindNestedElementByName("ExtraCameraLocationInformation");
    if (e2)
    {
      int numnest = e2->GetNumberOfNestedElements();
      for (int i = 0; i < numnest; ++i)
      {
        vtkPVXMLElement* child = e2->GetNestedElement(i);
        int slot = 0;
        child->GetScalarAttribute("slot", &slot);
        int cnumnest = child->GetNumberOfNestedElements();
        for (int j = 0; j < cnumnest; ++j)
        {
          vtkPVXMLElement* gchild = child->GetNestedElement(j);
          int id = 0;
          gchild->GetScalarAttribute("id", &id);
          int vis;
          gchild->GetScalarAttribute("visibility", &vis);
          vtkSMProxy* proxy = locator->LocateProxy(id);
          if (!proxy)
          {
            vtkErrorMacro("unable to lookup proxy for id " << id);
          }
          else
          {
            this->Internals->Locations[slot].Visibility[proxy] = (vis != 0 ? true : false);
          }
        }
      }
    }
  }

  for (auto& loc : this->Internals->Locations)
  {
    // navigation panel
    e->GetScalarAttribute("NavigationPanel", &loc.NavigationPanelVisibility);

    // load crops
    {
      vtkPVXMLElement* e2 = e->FindNestedElementByName("CropPlanes");
      if (e2)
      {
        int numnest = e2->GetNumberOfNestedElements();
        for (int i = 0; i < numnest; ++i)
        {
          vtkPVXMLElement* child = e2->GetNestedElement(i);
          std::array<double, 3> origin;
          std::array<double, 3> normal;
          child->GetScalarAttribute("origin0", origin.data());
          child->GetScalarAttribute("origin1", origin.data() + 1);
          child->GetScalarAttribute("origin2", origin.data() + 2);
          child->GetScalarAttribute("normal0", normal.data());
          child->GetScalarAttribute("normal1", normal.data() + 1);
          child->GetScalarAttribute("normal2", normal.data() + 2);
          loc.CropPlaneStates.emplace_back(origin, normal);
        }
      }
    }

    // load thick crops
    {
      vtkPVXMLElement* e2 = e->FindNestedElementByName("ThickCrops");
      if (e2)
      {
        int numnest = e2->GetNumberOfNestedElements();
        for (int i = 0; i < numnest; ++i)
        {
          std::array<double, 16> tform;
          vtkPVXMLElement* child = e2->GetNestedElement(i);
          for (int j = 0; j < 16; ++j)
          {
            std::ostringstream o;
            o << "transform" << j;
            child->GetScalarAttribute(o.str().c_str(), tform.data() + j);
          }
          loc.ThickCropStates.push_back(tform);
        }
      }
    }
  }

  int itmp = 0;
  if (e->GetScalarAttribute("CropSnapping", &itmp))
  {
    this->SetCropSnapping(itmp == 0 ? false : true);
  }

  // if we are in VR then applyState
  if (this->Internals->Interactor)
  {
    this->ApplyState();
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ApplyState()
{
  // set camera poses
  this->Internals->SavedCameraPoses.resize(this->Internals->Locations.size());
  for (std::size_t i = 0; i < this->Internals->Locations.size(); ++i)
  {
    if (this->Internals->Locations[i].Pose)
    {
      auto& src = this->Internals->Locations[i].Pose;
      auto& dst = this->Internals->SavedCameraPoses[i];

      dst.Position[0] = src->Position[0];
      dst.Position[1] = src->Position[1];
      dst.Position[2] = src->Position[2];
      dst.PhysicalViewUp[0] = src->PhysicalViewUp[0];
      dst.PhysicalViewUp[1] = src->PhysicalViewUp[1];
      dst.PhysicalViewUp[2] = src->PhysicalViewUp[2];
      dst.PhysicalViewDirection[0] = src->PhysicalViewDirection[0];
      dst.PhysicalViewDirection[1] = src->PhysicalViewDirection[1];
      dst.PhysicalViewDirection[2] = src->PhysicalViewDirection[2];
      dst.ViewDirection[0] = src->ViewDirection[0];
      dst.ViewDirection[1] = src->ViewDirection[1];
      dst.ViewDirection[2] = src->ViewDirection[2];
      dst.Translation[0] = src->Translation[0];
      dst.Translation[1] = src->Translation[1];
      dst.Translation[2] = src->Translation[2];
      dst.Distance = src->Distance;
      dst.MotionFactor = src->MotionFactor;
    }
  }

  this->XRInterfaceControls->UpdateCustomViewpointsToolbar();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ShowBillboard(
  const std::string& text, bool updatePosition, std::string const& textureFile)
{
  this->Widgets->ShowBillboard(text, updatePosition, textureFile);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::HideBillboard()
{
  this->Widgets->HideBillboard();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::UpdateBillboard(bool updatePosition)
{
  this->Widgets->UpdateBillboard(updatePosition);
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::EventCallback(vtkObject* caller, unsigned long eventID, void* calldata)
{
  // handle different events
  switch (eventID)
  {
    case vtkCommand::DeleteEvent:
    {
      this->HandleDeleteEvent(caller);
    }
    break;
    case vtkCommand::SaveStateEvent:
    {
      this->SaveLocationState(reinterpret_cast<std::uintptr_t>(calldata));
    }
    break;
    case vtkCommand::LoadStateEvent:
    {
      this->Internals->LoadLocationValue = reinterpret_cast<std::intptr_t>(calldata);
    }
    break;
    case vtkCommand::EndPickEvent:
    {
      this->Widgets->HandlePickEvent(caller, calldata);
    }
    break;
    case vtkCommand::ModifiedEvent:
    {
      auto vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
      vtkVRRay* ray = vtkVRRay::SafeDownCast(caller);
      if (vr_rw && ray)
      {
        // find the model
        vtkVRModel* model = vr_rw->GetModelForDevice(vtkEventDataDevice::LeftController);
        if (model && model->GetRay() == ray)
        {
          this->CollaborationClient->UpdateRay(model, vtkEventDataDevice::LeftController);
          return false;
        }
        model = vr_rw->GetModelForDevice(vtkEventDataDevice::RightController);
        if (model && model->GetRay() == ray)
        {
          this->CollaborationClient->UpdateRay(model, vtkEventDataDevice::RightController);
          return false;
        }
      }
    }
    break;
  }
  return false;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::GoToSavedLocation(
  std::size_t pos, double* collabTrans, double* collabDir)
{
  if (pos >= this->Internals->Locations.size())
  {
    return;
  }

  this->CollaborationClient->SetCurrentLocation(static_cast<int>(pos));

  auto& loc = this->Internals->Locations[pos];

  if (auto* vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
  {
    this->LoadPoseInternal(vr_rw, pos);
    vr_rw->UpdateHMDMatrixPose();
    vr_rw->SetPhysicalTranslation(collabTrans);
    vr_rw->SetPhysicalViewDirection(collabDir);
    vr_rw->UpdateHMDMatrixPose();
  }
  else
  {
    this->XRInterfacePolyfill->ApplyPose(
      loc.Pose.get(), this->Renderer, this->Internals->RenderWindow);
    this->Internals->LoadLocationValue = static_cast<int>(pos);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::LoadLocationState(std::size_t slot)
{
  if (slot >= this->Internals->Locations.size())
  {
    return;
  }

  this->CollaborationClient->GoToSavedLocation(static_cast<int>(slot));

  auto& loc = this->Internals->Locations[slot];

  // apply navigation panel
  this->SetShowNavigationPanel(loc.NavigationPanelVisibility);

  // clear crops
  this->collabRemoveAllCropPlanes();
  this->collabRemoveAllThickCrops();

  vtkSMPropertyHelper helper(this->SMView, "Representations");
  for (unsigned int i = 0; i < helper.GetNumberOfElements(); i++)
  {
    vtkSMProxy* repr = helper.GetAsProxy(i);
    vtkSMProperty* prop = repr ? repr->GetProperty("Visibility") : nullptr;
    if (prop)
    {
      auto ri = loc.Visibility.find(repr);
      bool vis = (vtkSMPropertyHelper(repr, "Visibility").GetAsInt() != 0 ? true : false);
      if (ri != loc.Visibility.end() && vis != ri->second)
      {
        vtkSMPropertyHelper(repr, "Visibility").Set((ri->second ? 1 : 0));
        repr->UpdateVTKObjects();
      }
    }
  }

  for (auto i : loc.CropPlaneStates)
  {
    this->AddACropPlane(i.first.data(), i.second.data());
  }

  // load thick crops
  vtkNew<vtkTransform> t;
  for (auto i : loc.ThickCropStates)
  {
    t->Identity();
    t->Concatenate(i.data());
    this->AddAThickCrop(t);
  }

  this->XRInterfaceControls->SetCurrentMotionFactor(loc.Pose->MotionFactor);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SaveLocationState(std::size_t slot)
{
  if (slot >= this->Internals->Locations.size())
  {
    this->Internals->Locations.resize(slot + 1);
  }

  vtkPVXRInterfaceHelperLocation& sd = this->Internals->Locations[slot];
  *sd.Pose = this->Internals->SavedCameraPoses[slot];

  this->Widgets->SaveLocationState(sd);

  vtkSMPropertyHelper helper(this->SMView, "Representations");
  for (unsigned int i = 0; i < helper.GetNumberOfElements(); i++)
  {
    vtkSMProxy* repr = helper.GetAsProxy(i);
    vtkSMProperty* prop = repr ? repr->GetProperty("Visibility") : nullptr;
    if (prop)
    {
      sd.Visibility[repr] =
        (vtkSMPropertyHelper(repr, "Visibility").GetAsInt() != 0 ? true : false);
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ViewRemoved(vtkSMViewProxy* smview)
{
  // if this is not our view then we don't care
  if (this->SMView != smview)
  {
    return;
  }
  this->Quit();
  this->SMView = nullptr;
  this->Internals->View = nullptr;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::DoOneEvent()
{
  if (auto* vr_rw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow))
  {
    vtkVRRenderWindowInteractor::SafeDownCast(this->Internals->Interactor)
      ->DoOneEvent(vr_rw, this->Renderer);
  }
  else
  {
    double dist = this->Renderer->GetActiveCamera()->GetDistance();
    this->Renderer->ResetCameraClippingRange();
    double farz = this->Renderer->GetActiveCamera()->GetClippingRange()[1];
    this->Renderer->GetActiveCamera()->SetClippingRange(dist * 0.1, farz + 3 * dist);
    this->SMView->StillRender();
    this->NeedStillRender = false;
  }
}

//----------------------------------------------------------------------------
class vtkEndRenderObserver : public vtkCommand
{
public:
  static vtkEndRenderObserver* New() { return new vtkEndRenderObserver; }

  void Execute(vtkObject* vtkNotUsed(caller), unsigned long vtkNotUsed(event),
    void* vtkNotUsed(calldata)) override
  {
    if (!this->ObserverWindow)
    {
      return;
    }

    if (!this->ObserverDraw)
    {
      // use a simple vertex shader
      // remove clang option once we move to cpp11 on clang
      std::string vshader = R"***(
        //VTK::System::Dec
        in vec4 ndCoordIn;
      in vec2 texCoordIn;
      out vec2 texCoords;
      uniform vec4 aspect;
      void main()
      {
        gl_Position = ndCoordIn * aspect * vec4(1.5, 1.5, 1.0, 1.0);
        texCoords = texCoordIn;
      }
      )***";

      // just add the standard VTK header to the fragment shader
      std::string fshader = "//VTK::System::Dec\n\n";

      fshader += R"***(
        in vec2 texCoords;
      out vec4 fragColor;
      uniform sampler2D screenTex;
      void main() { fragColor = vec4(texture(screenTex, texCoords.xy).rgb, 1.0); }
        )***";
      this->ObserverDraw =
        new vtkOpenGLQuadHelper(this->ObserverWindow, vshader.c_str(), fshader.c_str(), "");
    }
    else
    {
      this->ObserverWindow->GetShaderCache()->ReadyShaderProgram(this->ObserverDraw->Program);
    }

    auto& prog = this->ObserverDraw->Program;

    vtkOpenGLState* ostate = this->ObserverWindow->GetState();

    // push and bind
    ostate->PushFramebufferBindings();
    this->ObserverWindow->GetRenderFramebuffer()->Bind();
    this->ObserverWindow->GetRenderFramebuffer()->ActivateDrawBuffer(0);

    this->ObserverWindow->GetState()->vtkglDepthMask(GL_FALSE);
    this->ObserverWindow->GetState()->vtkglDisable(GL_DEPTH_TEST);

    int* size = this->ObserverWindow->GetSize();
    this->ObserverWindow->GetState()->vtkglViewport(0, 0, size[0], size[1]);
    this->ObserverWindow->GetState()->vtkglScissor(0, 0, size[0], size[1]);

    float faspect[4];
    faspect[0] = static_cast<float>(ResolveSize[0] * size[1]) / (ResolveSize[1] * size[0]);
    faspect[1] = 1.0;
    faspect[2] = 1.0;
    faspect[3] = 1.0;
    prog->SetUniform4f("aspect", faspect);
    // pass to ObserverTexture
    if (this->ObserverTexture->GetHandle() != this->RenderTextureHandle)
    {
      this->ObserverTexture->AssignToExistingTexture(this->RenderTextureHandle, GL_TEXTURE_2D);
    }

    this->ObserverTexture->Activate();
    prog->SetUniformi("screenTex", this->ObserverTexture->GetTextureUnit());

    // draw the full screen quad using the special shader
    this->ObserverDraw->Render();

    this->ObserverTexture->Deactivate();
    ostate->PopFramebufferBindings();
  }

  vtkOpenGLRenderWindow* ObserverWindow = nullptr;
  unsigned int RenderTextureHandle = 0;
  int ResolveSize[2];
  vtkSmartPointer<vtkTextureObject> ObserverTexture;
  vtkOpenGLQuadHelper* ObserverDraw = nullptr;

  void Initialize(vtkOpenGLRenderWindow* rw, unsigned int handle, int* resolveSize)
  {
    this->ObserverWindow = rw;
    this->RenderTextureHandle = handle;
    this->ResolveSize[0] = resolveSize[0];
    this->ResolveSize[1] = resolveSize[1];
    if (!this->ObserverTexture)
    {
      this->ObserverTexture = vtkSmartPointer<vtkTextureObject>::New();
      this->ObserverTexture->SetMagnificationFilter(vtkTextureObject::Linear);
      this->ObserverTexture->SetMinificationFilter(vtkTextureObject::Linear);
    }
    this->ObserverTexture->SetContext(rw);
  }

protected:
  vtkEndRenderObserver()
  {
    this->ObserverWindow = nullptr;
    this->ObserverTexture = nullptr;
    this->ObserverDraw = nullptr;
  }
  ~vtkEndRenderObserver() override
  {
    if (this->ObserverDraw != nullptr)
    {
      delete this->ObserverDraw;
      this->ObserverDraw = nullptr;
    }
    if (this->ObserverTexture != nullptr)
    {
      this->ObserverTexture = nullptr;
    }
  }
};

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::UpdateClippingRange()
{
  if (!this->Renderer || !this->Renderer->GetActiveCamera())
  {
    return;
  }

  auto* renderWindow = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  if (!renderWindow)
  {
    this->Renderer->ResetCameraClippingRange();
    return;
  }

  const double physicalScale =
    renderWindow->GetPhysicalScale() > 0.0 ? renderWindow->GetPhysicalScale() : 1.0;

  double viewerWorld[3] = { 0.0, 0.0, 0.0 };
  vtkNew<vtkMatrix4x4> hmdToWorld;
  if (renderWindow->GetDeviceToWorldMatrixForDevice(
        vtkEventDataDevice::HeadMountedDisplay, hmdToWorld))
  {
    viewerWorld[0] = hmdToWorld->GetElement(0, 3);
    viewerWorld[1] = hmdToWorld->GetElement(1, 3);
    viewerWorld[2] = hmdToWorld->GetElement(2, 3);
  }
  else
  {
    double trans[3] = { 0.0, 0.0, 0.0 };
    renderWindow->GetPhysicalTranslation(trans);
    viewerWorld[0] = -trans[0];
    viewerWorld[1] = -trans[1];
    viewerWorld[2] = -trans[2];
  }

  double maxDistWorld = 0.0;
  const auto accumulateBounds = [&](const double bnds[6])
  {
    if (!bnds || !vtkMath::AreBoundsInitialized(bnds))
    {
      return;
    }
    for (int k = 0; k < 2; ++k)
    {
      for (int j = 0; j < 2; ++j)
      {
        for (int i = 0; i < 2; ++i)
        {
          const double corner[3] = { bnds[i], bnds[2 + j], bnds[4 + k] };
          const double dist = std::sqrt(vtkMath::Distance2BetweenPoints(corner, viewerWorld));
          maxDistWorld = std::max(maxDistWorld, dist);
        }
      }
    }
  };

  double visibleBounds[6];
  this->Renderer->ComputeVisiblePropBounds(visibleBounds);
  accumulateBounds(visibleBounds);

  if (this->Internals->ShowFloor && this->Internals->WorldFloorActor &&
    this->Renderer->HasViewProp(this->Internals->WorldFloorActor))
  {
    accumulateBounds(this->Internals->WorldFloorActor->GetBounds());
  }

  constexpr double minNearPhysical = 0.05;
  constexpr double minFarPhysical = 100.0;
  const double farPhysical =
    std::max(minFarPhysical, (maxDistWorld / physicalScale) * 1.5 + 25.0);
  const double nearPhysical = std::max(minNearPhysical, farPhysical / 10000.0);

  this->Renderer->GetActiveCamera()->SetClippingRange(
    nearPhysical * physicalScale, farPhysical * physicalScale);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::RenderXRView()
{
  if (this->Internals->ObserverWidget)
  {
    vtkRenderer* ren = this->Internals->RenderWindow->GetRenderers()->GetFirstRenderer();

#if XRINTERFACE_HAS_OPENXRREMOTING_SUPPORT
    vtkSmartPointer<vtkWin32OpenGLDXRenderWindow> hw = nullptr;
    if (this->UseOpenXR && this->UseOpenXRRemoting)
    {
      hw = vtkWin32OpenGLDXRenderWindow::SafeDownCast(
        vtkOpenXRRemotingRenderWindow::SafeDownCast(this->Internals->RenderWindow)
          ->GetHelperWindow());
      if (hw)
      {
        hw->Lock();
      }
    }
#endif

    vtkVRRenderWindow* vrrw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);

    // bind framebuffer with texture
    this->Internals->RenderWindow->GetState()->PushFramebufferBindings();
    this->Internals->RenderWindow->GetRenderFramebuffer()->Bind();
    this->Internals->RenderWindow->GetRenderFramebuffer()->ActivateDrawBuffer(0);

    // save old camera
    auto* ocam = ren->GetActiveCamera();

    // update observer camera based on oldCam
    // watch for sudden jumps
    double pos[3];
    double dop[3];
    double vup[3];
    double fp[3];
    ocam->GetPosition(pos);
    ocam->GetFocalPoint(fp);
    ocam->GetDirectionOfProjection(dop);
    ocam->GetViewUp(vup);
    double distance = ocam->GetDistance();

    auto* opos = this->Internals->ObserverCamera->GetPosition();
    auto* odop = this->Internals->ObserverCamera->GetDirectionOfProjection();
    auto* ovup = this->Internals->ObserverCamera->GetViewUp();

    // adjust ratio based on current delta
    double ratio = 0.0;
    double angle = vtkMath::DegreesFromRadians(acos(vtkMath::Dot(vup, ovup)));
    if (angle > 3.0)
    {
      ratio = (angle - 3.0) / 27.0;
    }
    ratio = ratio > 1.0 ? 1.0 : ratio;
    double ratio2 = 1.0 - ratio;
    ocam->SetViewUp(ratio * vup[0] + ratio2 * ovup[0], ratio * vup[1] + ratio2 * ovup[1],
      ratio * vup[2] + ratio2 * ovup[2]);

    // adjust ratio based on movement
    double moveDist = sqrt(vtkMath::Distance2BetweenPoints(pos, opos));
    double scale = vrrw->GetPhysicalScale();
    moveDist /= scale;
    ratio = 0.0;
    if (moveDist > 0.05) // in meters
    {
      ratio = (moveDist - 0.05) / 0.5;
    }
    ratio = ratio > 1.0 ? 1.0 : ratio;
    ratio2 = 1.0 - ratio;
    ocam->SetPosition(ratio * pos[0] + ratio2 * opos[0], ratio * pos[1] + ratio2 * opos[1],
      ratio * pos[2] + ratio2 * opos[2]);

    ratio = 0.0;
    angle = vtkMath::DegreesFromRadians(acos(vtkMath::Dot(dop, odop)));
    if (angle > 3.0)
    {
      ratio = (angle - 3.0) / 27.0;
    }
    ratio = ratio > 1.0 ? 1.0 : ratio;
    ratio2 = 1.0 - ratio;
    double npos[3];
    ocam->GetPosition(npos);
    double ndop[3] = { ratio * dop[0] + ratio2 * odop[0], ratio * dop[1] + ratio2 * odop[1],
      ratio * dop[2] + ratio2 * odop[2] };
    vtkMath::Normalize(ndop);
    ocam->SetFocalPoint(
      npos[0] + distance * ndop[0], npos[1] + distance * ndop[1], npos[2] + distance * ndop[2]);

    // store new values
    this->Internals->ObserverCamera->SetPosition(ocam->GetPosition());
    this->Internals->ObserverCamera->SetFocalPoint(ocam->GetFocalPoint());
    this->Internals->ObserverCamera->SetViewUp(ocam->GetViewUp());

    // render
    this->Internals->RenderWindow->GetRenderers()->Render();
    vrrw->RenderModels();

    // restore
    ocam->SetPosition(pos);
    ocam->SetFocalPoint(fp);
    ocam->SetViewUp(vup);

    // resolve the framebuffer
    this->Internals->RenderWindow->GetDisplayFramebuffer()->Bind(GL_DRAW_FRAMEBUFFER);

    int* size = this->Internals->RenderWindow->GetDisplayFramebuffer()->GetLastSize();
    glBlitFramebuffer(
      0, 0, size[0], size[1], 0, 0, size[0], size[1], GL_COLOR_BUFFER_BIT, GL_LINEAR);

    // unbind framebuffer
    this->Internals->RenderWindow->GetState()->PopFramebufferBindings();

    // do a FSQ render
    this->Internals->ObserverWidget->renderWindow()->Render();
    this->Internals->RenderWindow->MakeCurrent();

#if XRINTERFACE_HAS_OPENXRREMOTING_SUPPORT
    if (this->UseOpenXR && this->UseOpenXRRemoting && hw)
    {
      hw->Unlock();
    }
#endif
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ShowXRView()
{
  vtkVRRenderWindow* vrrw = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);
  if (!vrrw)
  {
    return;
  }

  if (!this->Internals->ObserverWidget)
  {
    vrrw->MakeCurrent();
    QOpenGLContext* ctx = QOpenGLContext::currentContext();

    this->Internals->ObserverWidget = new QVTKOpenGLWindow(ctx);
    this->Internals->ObserverWidget->setFormat(QVTKOpenGLWindow::defaultFormat());

    // we have to setup a close on main window close otherwise
    // qt will still think there is a toplevel window open and
    // will not close or destroy this view.
    pqMainWindowEventManager* mainWindowEventManager =
      pqApplicationCore::instance()->getMainWindowEventManager();
    QObject::connect(mainWindowEventManager, SIGNAL(close(QCloseEvent*)),
      this->Internals->ObserverWidget, SLOT(close()));

    vtkNew<vtkGenericOpenGLRenderWindow> observerWindow;
    observerWindow->GetState()->SetVBOCache(this->Internals->RenderWindow->GetVBOCache());
    this->Internals->ObserverWidget->setRenderWindow(observerWindow);
    this->Internals->ObserverWidget->resize(QSize(800, 600));
    this->Internals->ObserverWidget->show();

    vtkNew<vtkEndRenderObserver> endObserver;
    endObserver->Initialize(observerWindow,
      this->Internals->RenderWindow->GetDisplayFramebuffer()
        ->GetColorAttachmentAsTextureObject(0)
        ->GetHandle(),
      this->Internals->RenderWindow->GetSize());
    observerWindow->AddObserver(vtkCommand::RenderEvent, endObserver);
    observerWindow->SetMultiSamples(8);
  }
  else
  {
    this->Internals->ObserverWidget->show();
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::AttachToCurrentView(vtkSMViewProxy* smview)
{
  this->SMView = smview;
  this->Internals->View = vtkPVRenderView::SafeDownCast(smview->GetClientSideView());

  if (!this->Internals->View)
  {
    vtkErrorMacro("Attach without a valid view");
    return;
  }

  vtkOpenGLRenderer* pvRenderer =
    vtkOpenGLRenderer::SafeDownCast(this->Internals->View->GetRenderView()->GetRenderer());
  vtkOpenGLRenderWindow* pvRenderWindow =
    vtkOpenGLRenderWindow::SafeDownCast(pvRenderer->GetVTKWindow());

  // we support desktop and OpenVR
  this->XRInterfacePolyfill->SetRenderWindow(pvRenderWindow);
  this->Internals->RenderWindow = pvRenderWindow;
  this->Renderer = pvRenderer;
  this->Internals->Interactor = this->Internals->RenderWindow->GetInteractor();

  // add a pick observer
  this->Internals->Interactor->GetInteractorStyle()->AddObserver(
    vtkCommand::EndPickEvent, this, &vtkPVXRInterfaceHelper::EventCallback, 1.0);

  auto origLocked = this->Internals->View->GetLockBounds();

  // set locked bounds to prevent PV from setting it's own clipping range
  // which ignores avatars
  this->Internals->View->SetLockBounds(true);

  // start the event loop
  this->UpdateProps();
  this->Internals->RenderWindow->Render();
  this->Renderer->ResetCamera();
  this->Renderer->GetActiveCamera()->SetViewAngle(60);
  this->Renderer->ResetCameraClippingRange();
  this->ApplyState();
  this->Internals->Done = false;
  double lastRenderTime = 0;

  double minTime = 0.04; // 25 fps
  while (!this->Internals->Done)
  {
    // throttle rendering
    this->DoOneEvent();
    this->CollaborationClient->Render();

    QCoreApplication::processEvents();

    if (this->SMView && this->Internals->LoadLocationValue >= 0)
    {
      this->SMView->StillRender();
      this->LoadLocationState(this->Internals->LoadLocationValue);
      this->Internals->LoadLocationValue = -1;
      this->SMView->StillRender();
    }

    double currTime = vtkTimerLog::GetUniversalTime();
    if (currTime - lastRenderTime < minTime)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(
        static_cast<int>(1000.0 * (minTime - currTime + lastRenderTime))));
      lastRenderTime += minTime;
    }
    else
    {
      lastRenderTime = currTime;
    }
  }

  if (this->Internals->View)
  {
    this->Internals->View->SetLockBounds(origLocked);
  }

  // disconnect
  this->CollaborationClient->Disconnect();

  this->collabRemoveAllCropPlanes();
  this->collabRemoveAllThickCrops();

  this->HideBillboard();

  this->AddedProps->RemoveAllItems();
  this->Widgets->ReleaseGraphicsResources(); // must delete before the interactor

  this->Renderer = nullptr;
  this->Internals->Interactor = nullptr;
  this->Internals->RenderWindow = nullptr;
}

//----------------------------------------------------------------------------
std::string vtkPVXRInterfaceHelper::GetOpenXRRuntimeVersionString() const
{
  std::string output;

#if XRINTERFACE_HAS_OPENXR_SUPPORT
  vtkSmartPointer<vtkOpenXRManagerConnection> cs;

  if (this->UseOpenXR)
  {
#if XRINTERFACE_HAS_OPENXRREMOTING_SUPPORT
    if (this->UseOpenXRRemoting)
    {
      cs = vtkSmartPointer<vtkOpenXRManagerRemoteConnection>::New();
      output = "OpenXR Remoting runtime version: ";
    }
    else
#endif
    {
      cs = vtkSmartPointer<vtkOpenXRManagerConnection>::New();
      output = "OpenXR runtime version: ";
    }
  }

  const auto version = vtkOpenXRRenderWindow::QueryInstanceVersion(cs);

  if (version.Major == 0 && version.Minor == 0 && version.Patch == 0)
  {
    output += "unknown";
  }
  else
  {
    output += vtk::to_string(version.Major) += '.';
    output += vtk::to_string(version.Minor) += '.';
    output += vtk::to_string(version.Patch);
  }
#endif

  return output;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::SendToXR(vtkSMViewProxy* smview)
{
  this->SMView = smview;
  this->Internals->View = vtkPVRenderView::SafeDownCast(smview->GetClientSideView());

  if (!this->Internals->View)
  {
    vtkErrorMacro("Send to VR without a valid view");
    return;
  }

  // are we already in VR ?
  if (this->Internals->Interactor)
  {
    // just update the actors and return
    this->UpdateProps();
    return;
  }

  vtkOpenGLRenderer* pvRenderer =
    vtkOpenGLRenderer::SafeDownCast(this->Internals->View->GetRenderView()->GetRenderer());
  vtkOpenGLRenderWindow* pvRenderWindow =
    vtkOpenGLRenderWindow::SafeDownCast(pvRenderer->GetVTKWindow());

  std::string manifestDir;
  std::string pluginLocation = vtkPVXRInterfacePluginLocation::GetPluginLocation();
  if (!pluginLocation.empty())
  {
    // get the path
    manifestDir = vtksys::SystemTools::GetFilenamePath(pluginLocation) + "/";
  }
  else
  {
    qWarning("Unable to find action manifest directory from the plugin location");
  }

  vtkSmartPointer<vtkVRRenderWindow> renWin = nullptr;
  vtkSmartPointer<vtkVRRenderer> ren = nullptr;
  vtkSmartPointer<vtkVRRenderWindowInteractor> vriren = nullptr;

#if XRINTERFACE_HAS_OPENXR_SUPPORT
  if (this->UseOpenXR)
  {

#if XRINTERFACE_HAS_OPENXRREMOTING_SUPPORT
    if (this->UseOpenXRRemoting)
    {
      renWin = vtkSmartPointer<vtkOpenXRRemotingRenderWindow>::New();
      auto* renWinRemote = dynamic_cast<vtkOpenXRRemotingRenderWindow*>(renWin.Get());
      if (renWinRemote)
      {
        renWinRemote->SetRemotingIPAddress(this->RemotingAddress.c_str());
      }
      vtkNew<vtkWin32OpenGLDXRenderWindow> dxw;
      dxw->SetSharedRenderWindow(pvRenderWindow);
      renWin->SetHelperWindow(dxw);
    }
    else
#endif
    {
      renWin = vtkSmartPointer<vtkOpenXRRenderWindow>::New();
      renWin->MakeCurrent();
      renWin->SetHelperWindow(pvRenderWindow);
    }

    ren = vtkSmartPointer<vtkOpenXRRenderer>::New();
    vtkNew<vtkOpenXRRenderWindowInteractor> oxriren;
    vriren = oxriren;
    vriren->SetActionManifestDirectory(manifestDir);
    vriren->SetActionManifestFileName("pv_openxr_actions.json");

    oxriren->AddAction("showmenu",
      [this](vtkEventData* ed)
      {
        vtkEventDataForDevice* edd = ed->GetAsEventDataForDevice();
        if (edd && edd->GetAction() == vtkEventDataAction::Press)
        {
          this->ToggleShowControls();
        }
      });

    oxriren->AddAction("teleportaction",
      [this](vtkEventData* ed)
      {
        vtkEventDataDevice3D* edd = ed->GetAsEventDataDevice3D();
        auto* style = this->Internals->Interactor
          ? vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
          : nullptr;
        if (edd && style && this->Renderer &&
          edd->GetAction() == vtkEventDataAction::Release)
        {
          style->SetCurrentRenderer(this->Renderer);
          style->Teleportation3D(edd);
        }
      });

    oxriren->AddAction("thickcropstart",
      [this](vtkEventData* ed)
      {
        vtkEventDataForDevice* edd = ed->GetAsEventDataForDevice();
        if (edd && edd->GetAction() == vtkEventDataAction::Press)
        {
          this->Widgets->MoveThickCrops(this->Internals->LeftTrackPadPosition[0] > 0.0);
        }
      });

    oxriren->AddAction("thickcropdirection",
      [this](vtkEventData* ed)
      {
        vtkEventDataDevice3D* edd = ed->GetAsEventDataDevice3D();
        if (edd)
        {
          edd->GetTrackPadPosition(this->Internals->LeftTrackPadPosition);
        }
      });

    oxriren->AddAction("forwardthickcrop",
      [this](vtkEventData* ed)
      {
        vtkEventDataForDevice* edd = ed->GetAsEventDataForDevice();
        if (edd && edd->GetAction() == vtkEventDataAction::Press)
        {
          this->Widgets->MoveThickCrops(true);
        }
      });

    oxriren->AddAction("backthickcrop",
      [this](vtkEventData* ed)
      {
        vtkEventDataForDevice* edd = ed->GetAsEventDataForDevice();
        if (edd && edd->GetAction() == vtkEventDataAction::Press)
        {
          this->Widgets->MoveThickCrops(false);
        }
      });

    oxriren->AddAction("shownavigationpanel",
      [this](vtkEventData* ed)
      {
        vtkEventDataForDevice* edd = ed->GetAsEventDataForDevice();
        if (edd && edd->GetAction() == vtkEventDataAction::Press)
        {
          bool visibility = !this->Widgets->GetNavigationPanelVisibility();
          this->SetShowNavigationPanel(visibility);
          this->XRInterfaceControls->SetNavigationPanel(visibility);
        }
      });
  }
  else
#else
  (void)pvRenderWindow;
#endif
  {
#if XRINTERFACE_HAS_OPENVR_SUPPORT
    renWin = vtkSmartPointer<vtkOpenVRRenderWindow>::New();
    renWin->SetHelperWindow(pvRenderWindow);
    ren = vtkSmartPointer<vtkOpenVRRenderer>::New();
    vtkNew<vtkOpenVRRenderWindowInteractor> ovriren;
    vriren = ovriren;
    vriren->SetActionManifestDirectory(manifestDir);
    vriren->SetActionManifestFileName("pv_openvr_actions.json");

    ovriren->AddAction("/actions/vtk/in/ShowMenu", false,
      [this](vtkEventData* ed)
      {
        vtkEventDataForDevice* edd = ed->GetAsEventDataForDevice();
        if (edd && edd->GetAction() == vtkEventDataAction::Press)
        {
          this->ToggleShowControls();
        }
      });

    ovriren->AddAction("/actions/vtk/in/ForwardThickCrop", false,
      [this](vtkEventData* ed)
      {
        vtkEventDataForDevice* edd = ed->GetAsEventDataForDevice();
        if (edd && edd->GetAction() == vtkEventDataAction::Press)
        {
          this->Widgets->MoveThickCrops(true);
        }
      });

    ovriren->AddAction("/actions/vtk/in/BackThickCrop", false,
      [this](vtkEventData* ed)
      {
        vtkEventDataForDevice* edd = ed->GetAsEventDataForDevice();
        if (edd && edd->GetAction() == vtkEventDataAction::Press)
        {
          this->Widgets->MoveThickCrops(false);
        }
      });
#endif
  }

  this->Internals->RenderWindow = renWin;
  this->Renderer = ren;
  this->Internals->Interactor = vriren;

  if (!this->Internals->Interactor || !this->Internals->RenderWindow || !this->Renderer)
  {
    vtkErrorMacro("Attempted to SendToXR without any backend available");
    this->Internals->RenderWindow = nullptr;
    this->Internals->Interactor = nullptr;
    this->Renderer = nullptr;
    return;
  }

  this->XRInterfacePolyfill->SetRenderWindow(renWin);
  vtkVRInteractorStyle::SafeDownCast(this->Internals->Interactor->GetInteractorStyle())
    ->MapInputToAction(vtkCommand::Select3DEvent, VTKIS_PICK);

  this->AddObserver(vtkCommand::SaveStateEvent, this, &vtkPVXRInterfaceHelper::EventCallback, 1.0);
  this->AddObserver(vtkCommand::LoadStateEvent, this, &vtkPVXRInterfaceHelper::EventCallback, 1.0);

  // pvRenderWindow is a vtkGenericOpenglRenderWindow

  renWin->SetBaseStationVisibility(this->BaseStationVisibility);
  this->Internals->RenderWindow->SetNumberOfLayers(2);
  this->Internals->RenderWindow->AddRenderer(this->Renderer);
  this->Internals->RenderWindow->SetInteractor(this->Internals->Interactor);

  // Setup camera
  renWin->InitializeViewFromCamera(pvRenderer->GetActiveCamera());

  this->Renderer->SetUseImageBasedLighting(pvRenderer->GetUseImageBasedLighting());
  this->Renderer->SetEnvironmentTexture(pvRenderer->GetEnvironmentTexture());

  this->Renderer->RemoveCuller(this->Renderer->GetCullers()->GetLastItem());
  this->Renderer->SetBackground(pvRenderer->GetBackground());
  this->Renderer->AddObserver(
    vtkCommand::StartEvent, this, &vtkPVXRInterfaceHelper::UpdateClippingRange);
  this->Internals->RenderWindow->SetMultiSamples(this->MultiSample ? 8 : 0);

  // we always get first pick on events
  this->Internals->Interactor->AddObserver(
    vtkCommand::Select3DEvent, this, &vtkPVXRInterfaceHelper::InteractorEventCallback, 2.0);
  this->Internals->Interactor->AddObserver(
    vtkCommand::Move3DEvent, this, &vtkPVXRInterfaceHelper::InteractorEventCallback, 2.0);
  this->Internals->Interactor->AddObserver(
    vtkCommand::ViewerMovement3DEvent, this, &vtkPVXRInterfaceHelper::InteractorEventCallback, 3.0);
  this->Internals->Interactor->AddObserver(
    vtkCommand::Elevation3DEvent, this, &vtkPVXRInterfaceHelper::InteractorEventCallback, 3.0);
  this->Internals->Interactor->AddObserver(
    vtkCommand::NextPose3DEvent, this, &vtkPVXRInterfaceHelper::InteractorEventCallback, 3.0);

  // create 4 lights for even lighting
  pvRenderer->GetLights()->RemoveAllItems();
  {
    vtkNew<vtkLight> light;
    light->SetPosition(0.0, 1.0, 0.0);
    light->SetIntensity(1.0);
    light->SetLightTypeToSceneLight();
    this->Renderer->AddLight(light);
    pvRenderer->AddLight(light);
  }
  {
    vtkNew<vtkLight> light;
    light->SetPosition(0.8, -0.2, 0.0);
    light->SetIntensity(0.8);
    light->SetLightTypeToSceneLight();
    this->Renderer->AddLight(light);
    pvRenderer->AddLight(light);
  }
  {
    vtkNew<vtkLight> light;
    light->SetPosition(-0.3, -0.2, 0.7);
    light->SetIntensity(0.6);
    light->SetLightTypeToSceneLight();
    this->Renderer->AddLight(light);
    pvRenderer->AddLight(light);
  }
  {
    vtkNew<vtkLight> light;
    light->SetPosition(-0.3, -0.2, -0.7);
    light->SetIntensity(0.4);
    light->SetLightTypeToSceneLight();
    this->Renderer->AddLight(light);
    pvRenderer->AddLight(light);
  }

  // add a pick observer
  this->Internals->Interactor->GetInteractorStyle()->AddObserver(
    vtkCommand::EndPickEvent, this, &vtkPVXRInterfaceHelper::EventCallback, 1.0);

  this->Internals->RenderWindow->SetDesiredUpdateRate(200.0);
  this->Internals->Interactor->SetDesiredUpdateRate(200.0);
  this->Internals->Interactor->SetStillUpdateRate(200.0);

  this->Internals->RenderWindow->Initialize();
  vtkVRRenderWindow* vrRenWin = vtkVRRenderWindow::SafeDownCast(this->Internals->RenderWindow);

  if (vrRenWin && vrRenWin->GetVRInitialized())
  {
    // Set initial values
    this->SetRightTriggerMode(vtkPVXRInterfaceHelper::ORBIT);
    this->XRInterfaceControls->SetRightTriggerMode(vtkPVXRInterfaceHelper::ORBIT);
    this->SetMovementStyle(vtkVRInteractorStyle::FLY_STYLE);
    this->XRInterfaceControls->SetMovementStyle(vtkVRInteractorStyle::FLY_STYLE);
    this->XRInterfaceControls->SetCurrentMotionFactor(1);
    this->XRInterfaceControls->SetShowFloor(true);
    this->XRInterfaceControls->SetInteractiveRay(false);
    this->XRInterfaceControls->SetNavigationPanel(false);
    this->XRInterfaceControls->SetSnapCropPlanes(false);
    this->XRInterfaceControls->UpdateXRWidgets();

    // Ensure that the floor actor is displayed in case the checkbox
    // "Show Floor" stays checked between sessions
    bool shouldShowTheFloor = true;

    // As the OpenXRRemoting is only for the Hololens2 which is for AR application only,
    // we force to not display the floor for such context as it's not relevant
#if XRINTERFACE_HAS_OPENXRREMOTING_SUPPORT
    if (this->UseOpenXR && this->UseOpenXRRemoting)
    {
      shouldShowTheFloor = false;
    }
#endif
    // Use our world-anchored floor actor instead of vtkVRRenderer's physical floor.
    ren->SetShowFloor(false);

    // Retrieve initial View Up direction
    double* viewUpDir = renWin->GetPhysicalViewUp();

    if (viewUpDir[0] == -1)
    {
      this->XRInterfaceControls->SetCurrentViewUp("-X");
    }
    else if (viewUpDir[0] == 1)
    {
      this->XRInterfaceControls->SetCurrentViewUp("+X");
    }
    else if (viewUpDir[1] == -1)
    {
      this->XRInterfaceControls->SetCurrentViewUp("-Y");
    }
    else if (viewUpDir[1] == 1)
    {
      this->XRInterfaceControls->SetCurrentViewUp("+Y");
    }
    else if (viewUpDir[2] == -1)
    {
      this->XRInterfaceControls->SetCurrentViewUp("-Z");
    }
    else if (viewUpDir[2] == 1)
    {
      this->XRInterfaceControls->SetCurrentViewUp("+Z");
    }
    else
    {
      this->XRInterfaceControls->SetCurrentViewUp("");
    }

    // start the event loop
    if (this->UseOpenXR)
    {
      // OpenXR sessions start in XR_SESSION_STATE_IDLE and only begin once
      // DoOneEvent() polls XR_SESSION_STATE_READY. Initialize the interactor
      // before UpdateProps() (which calls DoOneEvent()) so action sets are
      // attached prior to xrBeginSession() and avoid calling xrWaitFrame()
      // before the session is running.
      this->Internals->Interactor->Initialize();
      this->UpdateProps();
    }
    else
    {
      this->UpdateProps();
      this->Internals->RenderWindow->Render();
    }
    this->Renderer->ResetCamera();
    this->UpdateClippingRange();
    this->ApplyState();
    this->UpdateWorldFloor();
    this->SetShowFloor(shouldShowTheFloor);

    this->Internals->Done = false;
    while (!this->Internals->Done)
    {
      this->DoOneEvent(); // calls render()
      this->Widgets->UpdateWidgetsFromParaView();
      this->RenderXRView();

      this->CollaborationClient->Render();
      QCoreApplication::processEvents();
      if (this->SMView && this->NeedStillRender)
      {
        this->SMView->StillRender();
        this->UpdateProps();
        this->NeedStillRender = false;
      }
      if (this->SMView && this->Internals->LoadLocationValue >= 0)
      {
        this->SMView->StillRender();
        this->LoadLocationState(this->Internals->LoadLocationValue);
        this->Internals->LoadLocationValue = -1;
        this->SMView->StillRender();
      }
    }
  }

  this->EndOrbit();
  this->StopFlyMovement();
  this->EndAllPropGrabs();
  this->EndMenuSliderDrag();

  // disconnect
  this->CollaborationClient->Disconnect();

  this->collabRemoveAllCropPlanes();
  this->collabRemoveAllThickCrops();

  if (this->Internals->ObserverWidget)
  {
    this->Internals->ObserverWidget->destroy();
    delete this->Internals->ObserverWidget;
    this->Internals->ObserverWidget = nullptr;
  }

  this->DestroyOrbitPivot();
  this->DestroyWorldFloor();
  this->AddedProps->RemoveAllItems();
  this->Widgets->ReleaseGraphicsResources(); // must delete before the interactor
  if (renWin)
  {
    renWin->SetHelperWindow(nullptr);
  }

  this->Internals->RenderWindow = nullptr;
  this->Internals->Interactor = nullptr;
  this->Renderer = nullptr;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ResetCamera()
{
  if (!this->Renderer)
  {
    return;
  }

  // Close menu
  this->ToggleShowControls();

  this->Renderer->ResetCamera();
  this->UpdateClippingRange();
  this->UpdateWorldFloor();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::ResetPositions()
{
  if (!this->Renderer)
  {
    return;
  }

  this->EndAllPropGrabs();
  this->Internals->RenderWindow->MakeCurrent();

  vtkCollectionSimpleIterator pit;
  vtkProp* prop;

  for (this->AddedProps->InitTraversal(pit); (prop = this->AddedProps->GetNextProp(pit));)
  {
    vtkProp3D* prop3d = vtkProp3D::SafeDownCast(prop);

    if (prop3d)
    {
      // Reset internal transformation
      prop3d->SetScale(1.0);
      prop3d->SetOrigin(0.0, 0.0, 0.0);
      prop3d->SetPosition(0.0, 0.0, 0.0);
      prop3d->SetOrientation(0.0, 0.0, 0.0);
    }
  }

  if (this->XRInterfaceControls)
  {
    this->XRInterfaceControls->UpdateXRWidgets();
  }
  this->DoOneEvent();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::UpdateProps()
{
  if (!this->Internals->View)
  {
    return;
  }

  vtkRenderer* pvRenderer = this->Internals->View->GetRenderView()->GetRenderer();

  if (!this->Renderer)
  {
    return;
  }

  this->Internals->RenderWindow->MakeCurrent();
  if (pvRenderer->GetViewProps()->GetMTime() > this->Internals->PropUpdateTime ||
    this->AddedProps->GetNumberOfItems() == 0)
  {
    // remove prior props
    vtkCollectionSimpleIterator pit;
    vtkProp* prop;

    // if in VR remove props from VR renderer
    if (this->Renderer != pvRenderer)
    {
      for (this->AddedProps->InitTraversal(pit); (prop = this->AddedProps->GetNextProp(pit));)
      {
        this->Renderer->RemoveViewProp(prop);
      }
    }

    vtkPropCollection* pcol = pvRenderer->GetViewProps();
    this->AddedProps->RemoveAllItems();
    for (pcol->InitTraversal(pit); (prop = pcol->GetNextProp(pit));)
    {
      // look for plane widgets and QWidgetRepresentations and do not add
      // them as we will be creating copies for VR so that we can interact
      // with them.
      auto* impPlane = vtkImplicitPlaneRepresentation::SafeDownCast(prop);
      auto* dsImpPlane = vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(prop);
      auto* qwidgetrep = vtkQWidgetRepresentation::SafeDownCast(prop);
      if (impPlane || dsImpPlane || qwidgetrep)
      {
        continue;
      }

      this->AddedProps->AddItem(prop);
      // if in VR add props to VR renderer
      if (this->Renderer != pvRenderer)
      {
        this->Renderer->AddViewProp(prop);
      }
    }
    this->Internals->PropUpdateTime.Modified();
  }

  vtkCollectionSimpleIterator clippingIterator;
  vtkProp* clippingProp;
  for (this->AddedProps->InitTraversal(clippingIterator);
       (clippingProp = this->AddedProps->GetNextProp(clippingIterator));)
  {
    this->Widgets->ApplyClippingPlanes(clippingProp);
  }

  this->DoOneEvent();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::Quit()
{
  this->Internals->Done = true;
  this->Widgets->Quit();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceHelper::PrintSelf(ostream& os, vtkIndent indent)
{
  this->Superclass::PrintSelf(os, indent);
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceHelper::InVR()
{
  return this->Internals->Interactor != nullptr;
}
