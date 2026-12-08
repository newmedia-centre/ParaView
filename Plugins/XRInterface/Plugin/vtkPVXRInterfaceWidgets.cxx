// SPDX-FileCopyrightText: Copyright (c) Kitware Inc.
// SPDX-License-Identifier: BSD-3-Clause
#include "vtkPVXRInterfaceWidgets.h"

#include "vtk3DWidgetRepresentation.h"
#include "vtkAbstractMapper3D.h"
#include "vtkAbstractVolumeMapper.h"
#include "vtkAbstractWidget.h"
#include "vtkActor.h"
#include "vtkAssemblyPath.h"
#include "vtkBoxRepresentation.h"
#include "vtkBoxWidget2.h"
#include "vtkCamera.h"
#include "vtkCellData.h"
#include "vtkCellPicker.h"
#include "vtkCompositeDataSet.h"
#include "vtkDataObjectTreeIterator.h"
#include "vtkDisplaySizedImplicitPlaneRepresentation.h"
#include "vtkDisplaySizedImplicitPlaneWidget.h"
#include "vtkDistanceRepresentation3D.h"
#include "vtkDistanceWidget.h"
#include "vtkGeometryRepresentation.h"
#include "vtkIdList.h"
#include "vtkImageData.h"
#include "vtkImplicitPlaneRepresentation.h"
#include "vtkImplicitPlaneWidget2.h"
#include "vtkInformation.h"
#include "vtkJPEGReader.h"
#include "vtkMapper.h"
#include "vtkMath.h"
#include "vtkMatrix4x4.h"
#include "vtkObjectFactory.h"
#include "vtkOpenGLRenderer.h"
#include "vtkPVDataRepresentation.h"
#include "vtkPVLODActor.h"
#include "vtkPVRenderView.h"
#include "vtkPVXRInterfaceCollaborationClient.h"
#include "vtkPVXRInterfaceHelper.h"
#include "vtkPlane.h"
#include "vtkPlaneCollection.h"
#include "vtkPlaneSource.h"
#include "vtkPointHandleRepresentation3D.h"
#include "vtkPolyData.h"
#include "vtkPolyDataMapper.h"
#include "vtkProp.h"
#include "vtkPropCollection.h"
#include "vtkProperty.h"
#include "vtkQWidgetRepresentation.h"
#include "vtkQWidgetWidget.h"
#include "vtkRenderWindowInteractor.h"
#include "vtkSMPropertyHelper.h"
#include "vtkSMProxy.h"
#include "vtkSMProxyIterator.h"
#include "vtkSMRepresentationProxy.h"
#include "vtkSMSessionProxyManager.h"
#include "vtkSMSourceProxy.h"
#include "vtkSMUncheckedPropertyHelper.h"
#include "vtkSMViewProxy.h"
#include "vtkSelection.h"
#include "vtkSelectionNode.h"
#include "vtkStringArray.h"
#include "vtkStringFormatter.h"
#include "vtkStringScanner.h"
#include "vtkTextActor3D.h"
#include "vtkTextProperty.h"
#include "vtkTexture.h"
#include "vtkTimerLog.h"
#include "vtkTransform.h"
#include "vtkVRFollower.h"
#include "vtkVRInteractorStyle.h"
#include "vtkVRPanelRepresentation.h"
#include "vtkVRPanelWidget.h"
#include "vtkVRRenderWindow.h"
#include "vtkVector.h"
#include "vtkView.h"
#include "vtkVolume.h"
#include "vtkWidgetEvent.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <sstream>

#if PARAVIEW_USE_QTWEBENGINE
#include "vtkWebPageRepresentation.h"
#endif

#include <QWidget>

vtkStandardNewMacro(vtkPVXRInterfaceWidgets);

//----------------------------------------------------------------------------
#if XRINTERFACE_HAS_IMAGO_SUPPORT
#include "vtkPVImagoLoader.inl"
#else
class vtkImagoLoader
{
public:
  bool GetHttpImage(std::string const&, std::future<vtkImageData*>&) { return true; }
  bool GetImage(std::string const&, std::future<vtkImageData*>&) { return true; }
  bool Login(std::string const&, std::string const&) { return false; }
  bool IsLoggedIn() { return false; }

  void SetWorkspace(std::string const&) {}
  void SetDataset(std::string const&) {}
  void SetImageryType(std::string const&) {}
  void SetImageType(std::string const&) {}

  void GetWorkspaces(std::vector<std::string>&) {}
  void GetDatasets(std::vector<std::string>&) {}
  void GetImageryTypes(std::vector<std::string>&) {}
  void GetImageTypes(std::vector<std::string>&) {}
};
#endif

//----------------------------------------------------------------------------
namespace
{
vtkPVDataRepresentation* FindRepresentation(vtkProp* prop, vtkView* view)
{
  int nr = view->GetNumberOfRepresentations();

  for (int i = 0; i < nr; ++i)
  {
    vtkGeometryRepresentation* gr =
      vtkGeometryRepresentation::SafeDownCast(view->GetRepresentation(i));
    if (gr && gr->GetActor() == prop)
    {
      return gr;
    }
  }
  return nullptr;
}

enum class PlaneDragMode
{
  None = 0,
  Move,
  Rotate
};

bool GetParaViewPlaneInfo(vtk3DWidgetRepresentation* widgetRep, double origin[3],
  double normal[3], double bounds[6], bool& hasBounds, vtkMTimeType& mtime, bool& visible)
{
  if (!widgetRep)
  {
    return false;
  }

  vtkAbstractWidget* widget = widgetRep->GetWidget();
  if (vtkImplicitPlaneWidget2::SafeDownCast(widget))
  {
    auto* rep = vtkImplicitPlaneRepresentation::SafeDownCast(widgetRep->GetRepresentation());
    if (!rep)
    {
      return false;
    }
    rep->GetOrigin(origin);
    rep->GetNormal(normal);
    mtime = rep->GetMTime();
    if (vtkPlane* plane = rep->GetUnderlyingPlane())
    {
      mtime = std::max(mtime, plane->GetMTime());
    }
    visible = rep->GetVisibility() != 0;
    const double* wb = rep->GetWidgetBounds();
    hasBounds = wb && vtkMath::AreBoundsInitialized(wb) &&
      ((wb[1] - wb[0]) > 0.0 || (wb[3] - wb[2]) > 0.0 || (wb[5] - wb[4]) > 0.0);
    if (hasBounds)
    {
      std::copy(wb, wb + 6, bounds);
    }
    return true;
  }

  if (vtkDisplaySizedImplicitPlaneWidget::SafeDownCast(widget))
  {
    auto* rep =
      vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(widgetRep->GetRepresentation());
    if (!rep)
    {
      return false;
    }
    rep->GetOrigin(origin);
    rep->GetNormal(normal);
    mtime = rep->GetMTime();
    if (vtkPlane* plane = rep->GetUnderlyingPlane())
    {
      mtime = std::max(mtime, plane->GetMTime());
    }
    visible = rep->GetVisibility() != 0;
    const double* wb = rep->GetWidgetBounds();
    hasBounds = wb && vtkMath::AreBoundsInitialized(wb) &&
      ((wb[1] - wb[0]) > 0.0 || (wb[3] - wb[2]) > 0.0 || (wb[5] - wb[4]) > 0.0);
    if (hasBounds)
    {
      std::copy(wb, wb + 6, bounds);
    }
    return true;
  }

  return false;
}

void SetParaViewPlaneInfo(
  vtk3DWidgetRepresentation* widgetRep, const double origin[3], const double normal[3])
{
  if (!widgetRep)
  {
    return;
  }
  if (auto* rep = vtkImplicitPlaneRepresentation::SafeDownCast(widgetRep->GetRepresentation()))
  {
    rep->SetOrigin(const_cast<double*>(origin));
    rep->SetNormal(const_cast<double*>(normal));
    rep->BuildRepresentation();
  }
  else if (auto* dsRep =
             vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(widgetRep->GetRepresentation()))
  {
    dsRep->SetOrigin(const_cast<double*>(origin));
    dsRep->SetNormal(const_cast<double*>(normal));
    dsRep->BuildRepresentation();
  }
}

bool GetXRPlaneOriginNormal(vtkAbstractWidget* widget, double origin[3], double normal[3])
{
  if (!widget)
  {
    return false;
  }
  if (auto* rep = vtkImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    rep->GetOrigin(origin);
    rep->GetNormal(normal);
    return true;
  }
  if (auto* dsRep =
        vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    dsRep->GetOrigin(origin);
    dsRep->GetNormal(normal);
    return true;
  }
  return false;
}

void SetXRPlaneOriginNormal(
  vtkAbstractWidget* widget, const double origin[3], const double normal[3])
{
  if (!widget)
  {
    return;
  }
  if (auto* rep = vtkImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    rep->SetOrigin(const_cast<double*>(origin));
    rep->SetNormal(const_cast<double*>(normal));
    rep->Modified();
    rep->BuildRepresentation();
  }
  else if (auto* dsRep =
             vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    dsRep->SetOrigin(const_cast<double*>(origin));
    dsRep->SetNormal(const_cast<double*>(normal));
    dsRep->Modified();
    dsRep->BuildRepresentation();
  }
}

vtkMTimeType GetXRPlaneMTime(vtkAbstractWidget* widget)
{
  if (!widget)
  {
    return 0;
  }
  if (auto* rep = vtkImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    vtkMTimeType mtime = rep->GetMTime();
    if (vtkPlane* plane = rep->GetUnderlyingPlane())
    {
      mtime = std::max(mtime, plane->GetMTime());
    }
    return mtime;
  }
  if (auto* dsRep =
        vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    vtkMTimeType mtime = dsRep->GetMTime();
    if (vtkPlane* plane = dsRep->GetUnderlyingPlane())
    {
      mtime = std::max(mtime, plane->GetMTime());
    }
    return mtime;
  }
  return widget->GetRepresentation() ? widget->GetRepresentation()->GetMTime() : 0;
}

void SetPlaneWidgetHighlight(vtkAbstractWidget* widget, PlaneDragMode mode)
{
  if (!widget)
  {
    return;
  }
  if (auto* rep = vtkImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    int state = vtkImplicitPlaneRepresentation::Outside;
    if (mode == PlaneDragMode::Move)
    {
      state = vtkImplicitPlaneRepresentation::MovingOrigin;
    }
    else if (mode == PlaneDragMode::Rotate)
    {
      state = vtkImplicitPlaneRepresentation::Rotating;
    }
    rep->SetInteractionState(state);
    rep->SetRepresentationState(state);
  }
  else if (auto* dsRep =
             vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    int state = vtkDisplaySizedImplicitPlaneRepresentation::Outside;
    if (mode == PlaneDragMode::Move)
    {
      state = vtkDisplaySizedImplicitPlaneRepresentation::MovingOrigin;
    }
    else if (mode == PlaneDragMode::Rotate)
    {
      state = vtkDisplaySizedImplicitPlaneRepresentation::Rotating;
    }
    dsRep->SetInteractionState(state);
    dsRep->SetRepresentationState(state);
  }
}

void SetPlaneWidgetSnapToAxes(vtkAbstractWidget* widget, bool snap)
{
  if (!widget)
  {
    return;
  }
  if (auto* rep = vtkImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    rep->SetSnapToAxes(snap);
  }
  else if (auto* dsRep =
             vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    dsRep->SetSnapToAxes(snap);
  }
}

bool IsTouchingPlaneWidget(vtkAbstractWidget* widget, vtkEventDataDevice3D* edd)
{
  if (!widget || !widget->GetEnabled() || !edd)
  {
    return false;
  }
  if (auto* rep = vtkImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    rep->SetInteractionState(vtkImplicitPlaneRepresentation::Moving);
    const int state =
      rep->ComputeComplexInteractionState(widget->GetInteractor(), widget, vtkWidgetEvent::Select3D, edd);
    return state != vtkImplicitPlaneRepresentation::Outside;
  }
  if (auto* dsRep =
        vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()))
  {
    dsRep->SetInteractionState(vtkDisplaySizedImplicitPlaneRepresentation::Moving);
    const int state = dsRep->ComputeComplexInteractionState(
      widget->GetInteractor(), widget, vtkWidgetEvent::Select3D, edd);
    return state != vtkDisplaySizedImplicitPlaneRepresentation::Outside;
  }
  return false;
}

struct PlaneWidgetActors
{
  vtkActor* PlaneActor = nullptr;
  vtkActor* EdgesActor = nullptr;
  vtkActor* ConeActor = nullptr;
  vtkActor* LineActor = nullptr;
  vtkActor* ConeActor2 = nullptr;
  vtkActor* SphereActor = nullptr;
};

bool GetPlaneWidgetActors(vtkAbstractWidget* widget, PlaneWidgetActors& out)
{
  out = {};
  if (!widget || !widget->GetEnabled() || !widget->GetRepresentation())
  {
    return false;
  }

  auto* widgetRep = widget->GetRepresentation();
  widgetRep->BuildRepresentation();
  vtkNew<vtkPropCollection> actors;
  widgetRep->GetActors(actors);

  const auto actorAt = [&](int idx) -> vtkActor*
  {
    return vtkActor::SafeDownCast(actors->GetItemAsObject(idx));
  };

  if (vtkImplicitPlaneRepresentation::SafeDownCast(widgetRep))
  {
    // GetActors() exposes outline (0), plane surface (1), frame edges (2),
    // positive cone (3), normal line (4), negative cone (5), center sphere (6).
    if (actors->GetNumberOfItems() < 7)
    {
      return false;
    }
    out.PlaneActor = actorAt(1);
    out.EdgesActor = actorAt(2);
    out.ConeActor = actorAt(3);
    out.LineActor = actorAt(4);
    out.ConeActor2 = actorAt(5);
    out.SphereActor = actorAt(6);
    return true;
  }

  if (vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(widgetRep))
  {
    // GetActors() exposes outline (0), disk plane (1), disk edges (2), intersection edges (3),
    // positive cone (4), normal line (5), negative cone (6), center sphere (7).
    if (actors->GetNumberOfItems() < 8)
    {
      return false;
    }
    out.PlaneActor = actorAt(1);
    out.EdgesActor = actorAt(2);
    out.ConeActor = actorAt(4);
    out.LineActor = actorAt(5);
    out.ConeActor2 = actorAt(6);
    out.SphereActor = actorAt(7);
    return true;
  }

  return false;
}

vtkPolyData* GetUpdatedActorPolyData(vtkActor* actor)
{
  vtkMapper* mapper = actor ? actor->GetMapper() : nullptr;
  if (!mapper)
  {
    return nullptr;
  }
  mapper->Update();
  return vtkPolyData::SafeDownCast(mapper->GetInput());
}

void TransformActorPoint(vtkActor* actor, const double inPt[3], double outPt[3])
{
  if (actor && actor->GetMatrix())
  {
    const double in[4] = { inPt[0], inPt[1], inPt[2], 1.0 };
    double out[4] = {};
    actor->GetMatrix()->MultiplyPoint(in, out);
    std::copy(out, out + 3, outPt);
  }
  else
  {
    std::copy(inPt, inPt + 3, outPt);
  }
}

void RayToSegmentClosest(const double rayOrigin[3], const double rayDir[3],
  const double segA[3], const double segB[3], double& rayDist, double& perpDist)
{
  const double e[3] = { segB[0] - segA[0], segB[1] - segA[1], segB[2] - segA[2] };
  const double w[3] = { rayOrigin[0] - segA[0], rayOrigin[1] - segA[1], rayOrigin[2] - segA[2] };
  const double b = vtkMath::Dot(rayDir, e);
  const double c = vtkMath::Dot(e, e);
  const double f = vtkMath::Dot(rayDir, w);
  const double g = vtkMath::Dot(e, w);
  const double denom = c - b * b;

  double u = 0.0;
  double t = 0.0;
  if (c <= 1e-18)
  {
    u = 0.0;
    t = std::max(0.0, -f);
  }
  else
  {
    u = denom > 1e-18 ? std::clamp((g - b * f) / denom, 0.0, 1.0) : 0.0;
    t = b * u - f;
    if (t < 0.0)
    {
      t = 0.0;
      u = std::clamp(g / c, 0.0, 1.0);
    }
  }

  const double diff[3] = {
    (rayOrigin[0] + t * rayDir[0]) - (segA[0] + u * e[0]),
    (rayOrigin[1] + t * rayDir[1]) - (segA[1] + u * e[1]),
    (rayOrigin[2] + t * rayDir[2]) - (segA[2] + u * e[2]),
  };
  rayDist = t;
  perpDist = vtkMath::Norm(diff);
}

bool PointInConvexPolygon3D(const double pt[3], const std::vector<std::array<double, 3>>& verts,
  const double planeNormal[3], double margin)
{
  if (verts.size() < 3)
  {
    return false;
  }
  bool allPos = true;
  bool allNeg = true;
  const std::size_t n = verts.size();
  for (std::size_t i = 0; i < n; ++i)
  {
    const auto& a = verts[i];
    const auto& b = verts[(i + 1) % n];
    const double e[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
    const double len = vtkMath::Norm(e);
    if (len <= 1e-12)
    {
      continue;
    }
    const double v[3] = { pt[0] - a[0], pt[1] - a[1], pt[2] - a[2] };
    double c[3];
    vtkMath::Cross(e, v, c);
    const double signedDist = vtkMath::Dot(c, planeNormal) / len;
    if (signedDist < -margin)
    {
      allPos = false;
    }
    if (signedDist > margin)
    {
      allNeg = false;
    }
  }
  return allPos || allNeg;
}

void CopyImplicitPlaneAppearance(
  vtkImplicitPlaneRepresentation* src, vtkImplicitPlaneRepresentation* dst, bool snapToAxes)
{
  if (!dst)
  {
    return;
  }
  dst->SetSnapToAxes(snapToAxes);
  if (!src)
  {
    return;
  }
  dst->SetPlaceFactor(src->GetPlaceFactor());
  dst->SetHandleSize(src->GetHandleSize());
  dst->SetDrawPlane(src->GetDrawPlane());
  dst->SetDrawOutline(src->GetDrawOutline());
  dst->SetTubing(src->GetTubing());
  dst->SetOutlineTranslation(src->GetOutlineTranslation());
  dst->SetOutsideBounds(src->GetOutsideBounds());
  dst->SetForegroundColor(src->GetPlaneProperty()->GetColor());
  dst->SetHandleColor(src->GetEdgesProperty()->GetColor());
  dst->SetInteractionColor(src->GetSelectedPlaneProperty()->GetColor());
  dst->SetEdgeColor(src->GetEdgesProperty()->GetColor());
  dst->GetPlaneProperty()->DeepCopy(src->GetPlaneProperty());
  dst->GetSelectedPlaneProperty()->DeepCopy(src->GetSelectedPlaneProperty());
  dst->GetOutlineProperty()->DeepCopy(src->GetOutlineProperty());
  dst->GetSelectedOutlineProperty()->DeepCopy(src->GetSelectedOutlineProperty());
  dst->GetEdgesProperty()->DeepCopy(src->GetEdgesProperty());
  dst->GetNormalProperty()->DeepCopy(src->GetNormalProperty());
  dst->GetSelectedNormalProperty()->DeepCopy(src->GetSelectedNormalProperty());
  dst->ConstrainToWidgetBoundsOff();
  dst->SetCropPlaneToBoundingBox(false);
}

void ApplyUncheckedPlaneToFilters(vtkSMViewProxy* view)
{
  if (!view || !view->GetSessionProxyManager())
  {
    return;
  }

  vtkNew<vtkSMProxyIterator> iter;
  iter->SetSessionProxyManager(view->GetSessionProxyManager());
  iter->Begin("sources");
  for (; !iter->IsAtEnd(); iter->Next())
  {
    auto* sourceProxy = vtkSMSourceProxy::SafeDownCast(iter->GetProxy());
    if (!sourceProxy)
    {
      continue;
    }
    bool updatedFilter = false;
    for (const char* propName : { "ClipFunction", "CutFunction", "SliceFunction", "Plane" })
    {
      vtkSMProxy* planeProxy =
        vtkSMPropertyHelper(sourceProxy, propName, /*quiet=*/true).GetAsProxy();
      if (!planeProxy || !planeProxy->GetProperty("Origin") || !planeProxy->GetProperty("Normal"))
      {
        continue;
      }
      const std::vector<double> uncheckedOrigin =
        vtkSMUncheckedPropertyHelper(planeProxy, "Origin", /*quiet=*/true).GetDoubleArray();
      const std::vector<double> checkedOrigin =
        vtkSMPropertyHelper(planeProxy, "Origin", /*quiet=*/true).GetDoubleArray();
      const std::vector<double> uncheckedNormal =
        vtkSMUncheckedPropertyHelper(planeProxy, "Normal", /*quiet=*/true).GetDoubleArray();
      const std::vector<double> checkedNormal =
        vtkSMPropertyHelper(planeProxy, "Normal", /*quiet=*/true).GetDoubleArray();
      bool changed = false;
      if (uncheckedOrigin.size() == 3 && uncheckedOrigin != checkedOrigin)
      {
        vtkSMPropertyHelper(planeProxy, "Origin").Set(uncheckedOrigin.data(), 3);
        changed = true;
      }
      if (uncheckedNormal.size() == 3 && uncheckedNormal != checkedNormal)
      {
        vtkSMPropertyHelper(planeProxy, "Normal").Set(uncheckedNormal.data(), 3);
        changed = true;
      }
      if (changed)
      {
        planeProxy->UpdateVTKObjects();
        updatedFilter = true;
      }
    }
    if (updatedFilter)
    {
      sourceProxy->UpdateVTKObjects();
    }
  }
}
}

//----------------------------------------------------------------------------
struct vtkPVXRInterfaceWidgets::vtkInternals
{
  struct RemoteCropInteraction
  {
    bool Active = false;
    PlaneDragMode Mode = PlaneDragMode::None;
    vtkAbstractWidget* Widget = nullptr;
    double RayDistance = 0.0;
    double AnchorYawRadians = 0.0;
    double Stick[2] = { 0.0, 0.0 };
    double LastDepthEventTime = 0.0;
    double BasePlaneOrigin[3] = { 0.0, 0.0, 0.0 };
    double BasePlaneNormal[3] = { 0.0, 0.0, 1.0 };
    double BaseOriginOffset[3] = { 0.0, 0.0, 0.0 };
    double LastWorldPosition[3] = { 0.0, 0.0, 0.0 };
    double LastWorldDirection[3] = { 0.0, 0.0, -1.0 };
    double LastWorldOrientation[4] = { 0.0, 0.0, 0.0, 1.0 };
    vtkNew<vtkMatrix4x4> BaseControllerRotationInverse;
  };

  vtkNew<vtkVRPanelWidget> NavWidget;
  vtkNew<vtkVRPanelRepresentation> NavRepresentation;
  vtkNew<vtkDistanceWidget> DistanceWidget;

  vtkNew<vtkTextActor3D> TextActor3D;
  vtkNew<vtkPlaneSource> ImagePlane;
  vtkNew<vtkActor> ImageActor;

  vtkPVDataRepresentation* LastPickedRepresentation = nullptr;
  vtkProp* LastPickedProp = nullptr;
  vtkPVDataRepresentation* PreviousPickedRepresentation = nullptr;
  std::vector<vtkIdType> SelectedCells;

  vtkDataSet* LastPickedDataSet = nullptr;
  vtkIdType LastPickedCellId = -1;
  vtkDataSet* PreviousPickedDataSet = nullptr;
  vtkIdType PreviousPickedCellId = -1;
  std::unique_ptr<vtkImagoLoader> ImagoLoader;
  std::map<vtkSMProxy*, vtkAbstractWidget*> WidgetsFromParaView;
  std::array<RemoteCropInteraction, vtkEventDataNumberOfDevices> RemoteCropInteractions;

  vtkSmartPointer<vtkImplicitPlaneWidget2> SectionPlane;
  double SectionPlaneSize = 0.0;
  vtkPVXRInterfaceWidgets::SectionPlaneCallback SectionPlaneChanged;
  bool SuppressParaViewPlaneWidget = false;

  void ClearInteractionForWidget(vtkAbstractWidget* widget)
  {
    if (!widget)
    {
      return;
    }
    for (auto& interaction : this->RemoteCropInteractions)
    {
      if (interaction.Widget == widget)
      {
        interaction = {};
      }
    }
  }
};

//----------------------------------------------------------------------------
vtkPVXRInterfaceWidgets::vtkPVXRInterfaceWidgets()
  : Internals(new vtkPVXRInterfaceWidgets::vtkInternals())
{
  this->Internals->NavRepresentation->GetTextActor()->GetTextProperty()->SetFontFamilyToCourier();
  this->Internals->NavRepresentation->GetTextActor()->GetTextProperty()->SetFrame(0);
  this->Internals->NavRepresentation->SetCoordinateSystemToLeftController();

  vtkNew<vtkDistanceRepresentation3D> drep;
  this->Internals->DistanceWidget->SetRepresentation(drep.Get());
  vtkNew<vtkVRFollower> fol;
  drep->SetLabelActor(fol.Get());
  vtkNew<vtkPointHandleRepresentation3D> hr;
  drep->SetHandleRepresentation(hr.Get());
  hr->SetHandleSize(40);

  drep->SetLabelFormat("Dist: {:g}\ndeltaX: {:g}\ndeltaY: {:g}\ndeltaZ: {:g}");

  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputConnection(this->Internals->ImagePlane->GetOutputPort());
  this->Internals->ImageActor->GetProperty()->SetAmbient(1.0);
  this->Internals->ImageActor->GetProperty()->SetDiffuse(0.0);
  this->Internals->ImageActor->SetMapper(mapper);
}

//----------------------------------------------------------------------------
vtkPVXRInterfaceWidgets::~vtkPVXRInterfaceWidgets() = default;

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::LoginToImago(std::string const& uid, std::string const& pw)
{
  return this->Internals->ImagoLoader->Login(uid, pw);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetImagoWorkspace(std::string val)
{
  this->Internals->ImagoLoader->SetWorkspace(val);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetImagoDataset(std::string val)
{
  this->Internals->ImagoLoader->SetDataset(val);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetImagoImageryType(std::string val)
{
  this->Internals->ImagoLoader->SetImageryType(val);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetImagoImageType(std::string val)
{
  this->Internals->ImagoLoader->SetImageType(val);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::GetImagoWorkspaces(std::vector<std::string>& vals)
{
  this->Internals->ImagoLoader->GetWorkspaces(vals);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::GetImagoDatasets(std::vector<std::string>& vals)
{
  this->Internals->ImagoLoader->GetDatasets(vals);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::GetImagoImageryTypes(std::vector<std::string>& vals)
{
  this->Internals->ImagoLoader->GetImageryTypes(vals);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::GetImagoImageTypes(std::vector<std::string>& vals)
{
  this->Internals->ImagoLoader->GetImageTypes(vals);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetLastEventData(vtkEventData* edd)
{
  this->LastEventData = edd;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetHelper(vtkPVXRInterfaceHelper* val)
{
  this->Helper = val;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::EventCallback(vtkObject* caller, unsigned long eventID, void*)
{
  // handle different events
  switch (eventID)
  {
    case vtkCommand::InteractionEvent:
    {
      {
        vtkImplicitPlaneWidget2* widget = vtkImplicitPlaneWidget2::SafeDownCast(caller);
        if (widget)
        {
          for (size_t i = 0; i < this->CropPlanes.size(); ++i)
          {
            if (this->CropPlanes[i] == widget)
            {
              this->Helper->GetCollaborationClient()->UpdateCropPlane(i, this->CropPlanes[i]);
              return false;
            }
          }
        }
      }
      {
        vtkBoxWidget2* widget = vtkBoxWidget2::SafeDownCast(caller);
        if (widget)
        {
          for (size_t i = 0; i < this->ThickCrops.size(); ++i)
          {
            if (this->ThickCrops[i] == widget)
            {
              this->Helper->GetCollaborationClient()->UpdateThickCrop(i, this->ThickCrops[i]);
              return false;
            }
          }
        }
      }
    }
    break;
  }
  return false;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::ReleaseGraphicsResources()
{
  this->Internals->DistanceWidget->SetInteractor(nullptr);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetShowNavigationPanel(bool val, vtkOpenGLRenderWindow* renderWindow)
{
  // ignored for simulated VR
  auto vr_rw = vtkVRRenderWindow::SafeDownCast(renderWindow);
  if (!vr_rw)
  {
    return;
  }

  if ((this->Internals->NavWidget->GetEnabled() != 0) == val)
  {
    return;
  }

  if (this->Internals->NavWidget->GetEnabled())
  {
    this->Internals->NavWidget->SetEnabled(0);
  }
  else
  {
    // add an observer on the left controller to update the bearing and position
    this->Internals->NavWidget->SetInteractor(renderWindow->GetInteractor());
    this->Internals->NavWidget->SetRepresentation(this->Internals->NavRepresentation.Get());
    this->Internals->NavRepresentation->SetText("\n Position not updated yet \n");
    double scale = vr_rw->GetPhysicalScale();

    double bnds[6] = { -0.3, 0.3, 0.01, 0.01, -0.01, -0.01 };
    double normal[3] = { 0, 2, 1 };
    double vup[3] = { 0, 1, -2 };
    this->Internals->NavRepresentation->PlaceWidgetExtended(bnds, normal, vup, scale);

    this->Internals->NavWidget->SetEnabled(1);
  }
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::GetNavigationPanelVisibility()
{
  return this->Internals->NavWidget->GetEnabled();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::UpdateNavigationText(
  vtkEventDataDevice3D* edd, vtkOpenGLRenderWindow* renderWindow)
{
  double pos[4];
  edd->GetWorldPosition(pos);
  pos[3] = 1.0;

  // use scale to control resolution, we want to show about
  // 2mm of resolution
  double scale = 1.0;
  auto vr_rw = vtkVRRenderWindow::SafeDownCast(renderWindow);
  if (vr_rw)
  {
    scale = vr_rw->GetPhysicalScale();
  }
  double sfactor = pow(10.0, floor(log10(scale * 0.002)));
  pos[0] = floor(pos[0] / sfactor) * sfactor;
  pos[1] = floor(pos[1] / sfactor) * sfactor;
  pos[2] = floor(pos[2] / sfactor) * sfactor;
  std::ostringstream toString;
  toString << std::resetiosflags(std::ios::adjustfield);
  toString << std::setiosflags(std::ios::left);
  toString << setprecision(7);
  toString << "\n Position:\n " << setw(8) << pos[0] << ", " << setw(8) << pos[1] << ", " << setw(8)
           << pos[2] << " \n";

  // compute the bearing, the bearing is the angle in
  // the XY plane
  edd->GetWorldDirection(pos);
  vtkVector3d vup(0, 0, 1);
  vtkVector3d vdir(0, 1, 0);
  vtkVector3d bear(pos);

  // remove any up component
  double upc = vup.Dot(bear);
  if (fabs(upc) < 1.0)
  {
    bear = bear - vup * upc;
    bear.Normalize();

    double theta = acos(bear.Dot(vdir));
    if (vup.Cross(bear).Dot(vdir) < 0.0)
    {
      theta = -theta;
    }
    theta = vtkMath::DegreesFromRadians(theta);
    theta = 0.1 * floor(theta * 10);
    toString << std::fixed;
    toString << setprecision(1);
    toString << " Bearing: " << setw(5) << theta << " East of North \n";
  }
  else
  {
    toString << " Bearing: undefined \n";
  }
  this->Internals->NavRepresentation->SetText(toString.str().c_str());
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::TakeMeasurement(vtkOpenGLRenderWindow* renWin)
{
  this->Internals->DistanceWidget->SetInteractor(renWin->GetInteractor());
  this->Internals->DistanceWidget->SetWidgetStateToStart();
  this->Internals->DistanceWidget->SetEnabled(0);
  this->Internals->DistanceWidget->SetEnabled(1);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::RemoveMeasurement()
{
  this->Internals->DistanceWidget->SetWidgetStateToStart();
  this->Internals->DistanceWidget->SetEnabled(0);
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::IsMeasurementEnabled() const
{
  return (this->Internals->DistanceWidget->GetEnabled() == 1);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::AddACropPlane(double* origin, double* normal)
{
  size_t i = this->CropPlanes.size();
  this->collabAddACropPlane(origin, normal);
  this->Helper->GetCollaborationClient()->UpdateCropPlane(i, this->CropPlanes[i]);
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::HandleRemoteCropPlaneSelect(
  vtkEventDataDevice3D* edd, bool* touchingWidget)
{
  if (touchingWidget)
  {
    *touchingWidget = false;
  }

  if (!edd)
  {
    return false;
  }

  const int deviceIndex = static_cast<int>(edd->GetDevice());
  if (deviceIndex < 0 || deviceIndex >= vtkEventDataNumberOfDevices)
  {
    return false;
  }

  auto& interaction = this->Internals->RemoteCropInteractions[deviceIndex];
  if (edd->GetAction() == vtkEventDataAction::Release)
  {
    if (!interaction.Active)
    {
      return false;
    }
    this->UpdateRemoteCropPlaneInteraction(edd);
    vtkAbstractWidget* widget = interaction.Widget;
    interaction = {};
    SetPlaneWidgetHighlight(widget, PlaneDragMode::None);
    if (widget)
    {
      widget->InvokeEvent(vtkCommand::EndInteractionEvent, nullptr);
    }
    return true;
  }
  if (edd->GetAction() != vtkEventDataAction::Press)
  {
    return interaction.Active;
  }
  interaction = {};
  const std::vector<vtkAbstractWidget*> planes = this->GetRayDraggablePlanes();

  double rayOrigin[3];
  double rayDirection[3];
  edd->GetWorldPosition(rayOrigin);
  edd->GetWorldDirection(rayDirection);
  if (vtkMath::Normalize(rayDirection) == 0.0)
  {
    return false;
  }

  // Preserve the widget's native origin and rotation-handle interactions when
  // the controller is physically touching one of its components.
  for (vtkAbstractWidget* widget : planes)
  {
    if (IsTouchingPlaneWidget(widget, edd))
    {
      if (touchingWidget)
      {
        *touchingWidget = true;
      }
      return false;
    }
  }

  double worldOrientation[4];
  edd->GetWorldOrientation(worldOrientation);
  double physicalScale = 1.0;
  if (this->Helper && this->Helper->GetRenderer())
  {
    if (auto* rw = vtkVRRenderWindow::SafeDownCast(this->Helper->GetRenderer()->GetVTKWindow()))
    {
      if (rw->GetPhysicalScale() > 0.0)
      {
        physicalScale = rw->GetPhysicalScale();
      }
    }
  }

  double nearestDistance = std::numeric_limits<double>::max();
  int nearestTier = std::numeric_limits<int>::max();
  double nearestRayMiss = std::numeric_limits<double>::max();
  vtkAbstractWidget* nearestWidget = nullptr;
  PlaneDragMode nearestMode = PlaneDragMode::None;
  for (vtkAbstractWidget* widget : planes)
  {
    PlaneWidgetActors parts;
    double planeOrigin[3] = {};
    double planeNormal[3] = {};
    if (!GetPlaneWidgetActors(widget, parts) ||
      !GetXRPlaneOriginNormal(widget, planeOrigin, planeNormal) ||
      vtkMath::Normalize(planeNormal) == 0.0)
    {
      continue;
    }

    double handleRadius = 0.0;
    if (vtkPolyData* spherePoly = GetUpdatedActorPolyData(parts.SphereActor))
    {
      const vtkIdType numPts = spherePoly->GetNumberOfPoints();
      for (vtkIdType i = 0; i < numPts; ++i)
      {
        double pt[3];
        TransformActorPoint(parts.SphereActor, spherePoly->GetPoint(i), pt);
        handleRadius =
          std::max(handleRadius, std::sqrt(vtkMath::Distance2BetweenPoints(pt, planeOrigin)));
      }
    }
    if (handleRadius <= 0.0)
    {
      handleRadius = 0.025 * physicalScale;
    }

    std::vector<std::array<double, 3>> borderVerts;
    double planeExtent = 0.0;
    if (vtkPolyData* planePoly = GetUpdatedActorPolyData(parts.PlaneActor))
    {
      if (planePoly->GetNumberOfCells() == 1)
      {
        vtkNew<vtkIdList> cellPtIds;
        planePoly->GetCellPoints(0, cellPtIds);
        const vtkIdType nVerts = cellPtIds->GetNumberOfIds();
        borderVerts.reserve(nVerts);
        for (vtkIdType i = 0; i < nVerts; ++i)
        {
          double pt[3];
          TransformActorPoint(parts.PlaneActor, planePoly->GetPoint(cellPtIds->GetId(i)), pt);
          borderVerts.push_back({ pt[0], pt[1], pt[2] });
          planeExtent =
            std::max(planeExtent, std::sqrt(vtkMath::Distance2BetweenPoints(pt, planeOrigin)));
        }
      }
      else
      {
        const vtkIdType numPts = planePoly->GetNumberOfPoints();
        for (vtkIdType i = 0; i < numPts; ++i)
        {
          double pt[3];
          TransformActorPoint(parts.PlaneActor, planePoly->GetPoint(i), pt);
          planeExtent =
            std::max(planeExtent, std::sqrt(vtkMath::Distance2BetweenPoints(pt, planeOrigin)));
        }
      }
    }
    if (planeExtent <= 0.0 && parts.PlaneActor)
    {
      const double* bnds = parts.PlaneActor->GetBounds();
      if (bnds && vtkMath::AreBoundsInitialized(bnds))
      {
        const double dx = bnds[1] - bnds[0];
        const double dy = bnds[3] - bnds[2];
        const double dz = bnds[5] - bnds[4];
        planeExtent = 0.5 * std::sqrt(dx * dx + dy * dy + dz * dz);
      }
    }
    if (planeExtent <= 0.0)
    {
      planeExtent = 0.5 * physicalScale;
    }

    double sMin = 0.0;
    double sMax = 0.0;
    for (vtkActor* arrowActor : { parts.LineActor, parts.ConeActor, parts.ConeActor2 })
    {
      vtkPolyData* poly = GetUpdatedActorPolyData(arrowActor);
      if (!poly)
      {
        continue;
      }
      const vtkIdType numPts = poly->GetNumberOfPoints();
      for (vtkIdType i = 0; i < numPts; ++i)
      {
        double pt[3];
        TransformActorPoint(arrowActor, poly->GetPoint(i), pt);
        double rel[3];
        vtkMath::Subtract(pt, planeOrigin, rel);
        const double s = vtkMath::Dot(rel, planeNormal);
        sMin = std::min(sMin, s);
        sMax = std::max(sMax, s);
      }
    }

    int bestTier = std::numeric_limits<int>::max();
    double bestDist = std::numeric_limits<double>::max();
    double bestMiss = std::numeric_limits<double>::max();
    PlaneDragMode bestMode = PlaneDragMode::None;

    const auto considerWidgetHit = [&](double dist, double miss, int tier, PlaneDragMode mode)
    {
      if (dist < 0.0 || tier > bestTier)
      {
        return;
      }
      if (tier < bestTier || bestMode == PlaneDragMode::None)
      {
        bestTier = tier;
        bestDist = dist;
        bestMiss = miss;
        bestMode = mode;
        return;
      }
      bool better = false;
      if (std::abs(dist - bestDist) <= 2.0 * handleRadius)
      {
        if (miss < bestMiss - 1e-6)
        {
          better = true;
        }
        else if (std::abs(miss - bestMiss) <= 1e-6 &&
          mode == PlaneDragMode::Move && bestMode != PlaneDragMode::Move)
        {
          better = true;
        }
      }
      else if (dist < bestDist)
      {
        better = true;
      }
      if (better)
      {
        bestTier = tier;
        bestDist = dist;
        bestMiss = miss;
        bestMode = mode;
      }
    };

    const double minBase = std::min(0.015 * physicalScale, 0.12 * planeExtent);
    const double maxRotR = std::max(minBase, 0.16 * planeExtent);
    const double maxMoveR = std::max(minBase, 0.18 * planeExtent);
    const double maxBorderR = std::max(minBase, 0.14 * planeExtent);

    // 1. Center sphere (Move)
    {
      double toOrigin[3];
      vtkMath::Subtract(planeOrigin, rayOrigin, toOrigin);
      const double t = vtkMath::Dot(toOrigin, rayDirection);
      if (t >= 0.0)
      {
        const double closestOnRay[3] = {
          rayOrigin[0] + t * rayDirection[0],
          rayOrigin[1] + t * rayDirection[1],
          rayOrigin[2] + t * rayDirection[2],
        };
        const double perp = std::sqrt(vtkMath::Distance2BetweenPoints(closestOnRay, planeOrigin));
        const double sphereR =
          std::min(maxMoveR, std::max(std::max(1.8 * handleRadius, 0.015 * t), minBase));
        if (perp <= sphereR)
        {
          considerWidgetHit(t, perp, 0, PlaneDragMode::Move);
        }
      }
    }

    // 2. Plane border edges (Move)
    if (borderVerts.size() >= 3)
    {
      const std::size_t n = borderVerts.size();
      for (std::size_t i = 0; i < n; ++i)
      {
        double t = 0.0;
        double perp = 0.0;
        RayToSegmentClosest(rayOrigin, rayDirection, borderVerts[i].data(),
          borderVerts[(i + 1) % n].data(), t, perp);
        if (t >= 0.0)
        {
          const double borderR =
            std::min(maxBorderR, std::max(std::max(1.6 * handleRadius, 0.02 * t), minBase));
          if (perp <= borderR)
          {
            considerWidgetHit(t, perp, 0, PlaneDragMode::Move);
          }
        }
      }
    }
    else
    {
      const double denom = vtkMath::Dot(rayDirection, planeNormal);
      if (std::abs(denom) > 1e-6)
      {
        double toOrigin[3];
        vtkMath::Subtract(planeOrigin, rayOrigin, toOrigin);
        const double t = vtkMath::Dot(toOrigin, planeNormal) / denom;
        if (t >= 0.0)
        {
          const double hitPoint[3] = {
            rayOrigin[0] + t * rayDirection[0],
            rayOrigin[1] + t * rayDirection[1],
            rayOrigin[2] + t * rayDirection[2],
          };
          const double r = std::sqrt(vtkMath::Distance2BetweenPoints(hitPoint, planeOrigin));
          const double diff = std::abs(r - planeExtent);
          const double borderR =
            std::min(maxBorderR, std::max(std::max(1.6 * handleRadius, 0.02 * t), minBase));
          if (diff <= borderR)
          {
            considerWidgetHit(t, diff, 0, PlaneDragMode::Move);
          }
        }
      }
    }

    // 3. Normal arrow shaft and cones (Rotate)
    {
      const double rClear =
        std::min(1.5 * handleRadius, 0.25 * std::max(std::abs(sMin), std::abs(sMax)));
      const auto testNormalSegment = [&](double sStart, double sEnd)
      {
        const double segA[3] = {
          planeOrigin[0] + sStart * planeNormal[0],
          planeOrigin[1] + sStart * planeNormal[1],
          planeOrigin[2] + sStart * planeNormal[2],
        };
        const double segB[3] = {
          planeOrigin[0] + sEnd * planeNormal[0],
          planeOrigin[1] + sEnd * planeNormal[1],
          planeOrigin[2] + sEnd * planeNormal[2],
        };
        double t = 0.0;
        double perp = 0.0;
        RayToSegmentClosest(rayOrigin, rayDirection, segA, segB, t, perp);
        if (t >= 0.0)
        {
          const double rotR =
            std::min(maxRotR, std::max(std::max(1.8 * handleRadius, 0.015 * t), minBase));
          if (perp <= rotR)
          {
            considerWidgetHit(t, perp, 0, PlaneDragMode::Rotate);
          }
        }
      };
      if (sMax > rClear)
      {
        testNormalSegment(rClear, sMax);
      }
      if (sMin < -rClear)
      {
        testNormalSegment(-rClear, sMin);
      }
    }

    // 4. Plane interior surface (Move)
    {
      const double denom = vtkMath::Dot(rayDirection, planeNormal);
      if (std::abs(denom) > 1e-6)
      {
        double toOrigin[3];
        vtkMath::Subtract(planeOrigin, rayOrigin, toOrigin);
        const double t = vtkMath::Dot(toOrigin, planeNormal) / denom;
        if (t >= 0.0)
        {
          const double hitPoint[3] = {
            rayOrigin[0] + t * rayDirection[0],
            rayOrigin[1] + t * rayDirection[1],
            rayOrigin[2] + t * rayDirection[2],
          };
          const double borderMargin =
            std::min(maxBorderR, std::max(std::max(1.2 * handleRadius, 0.015 * t), minBase));
          const bool inside = borderVerts.size() >= 3
            ? PointInConvexPolygon3D(hitPoint, borderVerts, planeNormal, borderMargin)
            : (std::sqrt(vtkMath::Distance2BetweenPoints(hitPoint, planeOrigin)) <=
                planeExtent + borderMargin);
          if (inside)
          {
            considerWidgetHit(t, 0.0, 1, PlaneDragMode::Move);
          }
        }
      }
    }

    if (bestMode != PlaneDragMode::None)
    {
      const bool closerDist = bestDist < nearestDistance - 1e-6;
      const bool sameDistBetterTier =
        std::abs(bestDist - nearestDistance) <= 1e-6 && bestTier < nearestTier;
      const bool sameDistSameTierBetterMiss =
        std::abs(bestDist - nearestDistance) <= 1e-6 && bestTier == nearestTier &&
        bestMiss < nearestRayMiss;
      if (closerDist || sameDistBetterTier || sameDistSameTierBetterMiss)
      {
        nearestDistance = bestDist;
        nearestTier = bestTier;
        nearestRayMiss = bestMiss;
        nearestWidget = widget;
        nearestMode = bestMode;
      }
    }
  }

  if (!nearestWidget ||
    !GetXRPlaneOriginNormal(
      nearestWidget, interaction.BasePlaneOrigin, interaction.BasePlaneNormal))
  {
    return false;
  }

  interaction.Active = true;
  interaction.Mode = nearestMode;
  interaction.Widget = nearestWidget;
  interaction.RayDistance = std::max(0.0, nearestDistance);
  interaction.AnchorYawRadians = 0.0;
  interaction.Stick[0] = 0.0;
  interaction.Stick[1] = 0.0;
  interaction.LastDepthEventTime = vtkTimerLog::GetUniversalTime();
  std::copy(rayOrigin, rayOrigin + 3, interaction.LastWorldPosition);
  std::copy(rayDirection, rayDirection + 3, interaction.LastWorldDirection);
  std::copy(worldOrientation, worldOrientation + 4, interaction.LastWorldOrientation);

  vtkNew<vtkMatrix4x4> baseRot;
  vtkMatrix4x4::MatrixFromRotation(
    worldOrientation[0], worldOrientation[1], worldOrientation[2], worldOrientation[3], baseRot);
  vtkMatrix4x4::Transpose(baseRot, interaction.BaseControllerRotationInverse);

  if (vtkMath::Normalize(interaction.BasePlaneNormal) == 0.0)
  {
    interaction.BasePlaneNormal[0] = 1.0;
  }
  const double hitPoint[3] = {
    rayOrigin[0] + interaction.RayDistance * rayDirection[0],
    rayOrigin[1] + interaction.RayDistance * rayDirection[1],
    rayOrigin[2] + interaction.RayDistance * rayDirection[2],
  };
  vtkMath::Subtract(interaction.BasePlaneOrigin, hitPoint, interaction.BaseOriginOffset);

  SetPlaneWidgetHighlight(nearestWidget, nearestMode);
  nearestWidget->InvokeEvent(vtkCommand::StartInteractionEvent, nullptr);
  return true;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::UpdateRemoteCropPlaneInteraction(vtkEventDataDevice3D* edd)
{
  if (!edd)
  {
    return false;
  }

  const int deviceIndex = static_cast<int>(edd->GetDevice());
  if (deviceIndex < 0 || deviceIndex >= vtkEventDataNumberOfDevices)
  {
    return false;
  }

  auto& interaction = this->Internals->RemoteCropInteractions[deviceIndex];
  double unusedOrigin[3];
  double unusedNormal[3];
  if (!interaction.Active || !interaction.Widget ||
    !GetXRPlaneOriginNormal(interaction.Widget, unusedOrigin, unusedNormal))
  {
    interaction = {};
    return false;
  }

  double physicalScale = 1.0;
  double worldUp[3] = { 0.0, 1.0, 0.0 };
  if (this->Helper && this->Helper->GetRenderer())
  {
    if (auto* renderWindow =
          vtkVRRenderWindow::SafeDownCast(this->Helper->GetRenderer()->GetVTKWindow()))
    {
      physicalScale = renderWindow->GetPhysicalScale();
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
  }

  // Advance any continuous thumbstick anchor adjustments smoothly each frame
  const double now = vtkTimerLog::GetUniversalTime();
  const double elapsed =
    interaction.LastDepthEventTime > 0.0 ? std::clamp(now - interaction.LastDepthEventTime, 0.0, 0.1)
                                         : 0.0;
  interaction.LastDepthEventTime = now;
  const bool rotatingOnly = interaction.Mode == PlaneDragMode::Rotate;
  if (elapsed > 0.0)
  {
    if (!rotatingOnly && interaction.Stick[1] != 0.0)
    {
      const double stepScale = std::max(0.35 * physicalScale, interaction.RayDistance);
      interaction.RayDistance = std::max(0.05 * physicalScale,
        interaction.RayDistance + interaction.Stick[1] * stepScale * 1.5 * elapsed);
    }
    if (interaction.Stick[0] != 0.0)
    {
      interaction.AnchorYawRadians +=
        -interaction.Stick[0] * vtkMath::RadiansFromDegrees(120.0) * elapsed;
    }
  }

  double rayOrigin[3];
  double rayDirection[3];
  double worldOrientation[4];
  edd->GetWorldPosition(rayOrigin);
  edd->GetWorldDirection(rayDirection);
  edd->GetWorldOrientation(worldOrientation);
  if (vtkMath::Normalize(rayDirection) > 0.0)
  {
    std::copy(rayOrigin, rayOrigin + 3, interaction.LastWorldPosition);
    std::copy(rayDirection, rayDirection + 3, interaction.LastWorldDirection);
    std::copy(worldOrientation, worldOrientation + 4, interaction.LastWorldOrientation);
  }
  else
  {
    std::copy(interaction.LastWorldPosition, interaction.LastWorldPosition + 3, rayOrigin);
    std::copy(interaction.LastWorldDirection, interaction.LastWorldDirection + 3, rayDirection);
    std::copy(
      interaction.LastWorldOrientation, interaction.LastWorldOrientation + 4, worldOrientation);
  }

  vtkNew<vtkMatrix4x4> currRot;
  vtkMatrix4x4::MatrixFromRotation(
    worldOrientation[0], worldOrientation[1], worldOrientation[2], worldOrientation[3], currRot);
  vtkNew<vtkMatrix4x4> deltaRot;
  vtkMatrix4x4::Multiply4x4(currRot, interaction.BaseControllerRotationInverse, deltaRot);
  if (interaction.AnchorYawRadians != 0.0)
  {
    vtkNew<vtkMatrix4x4> yawRot;
    vtkMatrix4x4::MatrixFromRotation(vtkMath::DegreesFromRadians(interaction.AnchorYawRadians),
      worldUp[0], worldUp[1], worldUp[2], yawRot);
    vtkNew<vtkMatrix4x4> combined;
    vtkMatrix4x4::Multiply4x4(yawRot, deltaRot, combined);
    deltaRot->DeepCopy(combined);
  }

  const double baseNormal4[4] = {
    interaction.BasePlaneNormal[0],
    interaction.BasePlaneNormal[1],
    interaction.BasePlaneNormal[2],
    0.0,
  };
  double newNormal4[4];
  deltaRot->MultiplyPoint(baseNormal4, newNormal4);
  double newNormal[3] = { newNormal4[0], newNormal4[1], newNormal4[2] };
  if (vtkMath::Normalize(newNormal) == 0.0)
  {
    std::copy(interaction.BasePlaneNormal, interaction.BasePlaneNormal + 3, newNormal);
  }

  if (rotatingOnly)
  {
    SetXRPlaneOriginNormal(interaction.Widget, interaction.BasePlaneOrigin, newNormal);
  }
  else
  {
    const double currAttach[3] = {
      rayOrigin[0] + interaction.RayDistance * rayDirection[0],
      rayOrigin[1] + interaction.RayDistance * rayDirection[1],
      rayOrigin[2] + interaction.RayDistance * rayDirection[2],
    };
    const double baseOffset4[4] = {
      interaction.BaseOriginOffset[0],
      interaction.BaseOriginOffset[1],
      interaction.BaseOriginOffset[2],
      0.0,
    };
    double rotatedOffset4[4];
    deltaRot->MultiplyPoint(baseOffset4, rotatedOffset4);
    double newOrigin[3] = {
      currAttach[0] + rotatedOffset4[0],
      currAttach[1] + rotatedOffset4[1],
      currAttach[2] + rotatedOffset4[2],
    };
    SetXRPlaneOriginNormal(interaction.Widget, newOrigin, newNormal);
  }

  interaction.Widget->InvokeEvent(vtkCommand::InteractionEvent, nullptr);
  return true;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::AdjustRemoteCropPlaneDistance(vtkEventDataDevice3D* edd)
{
  if (!edd)
  {
    return false;
  }

  const int deviceIndex = static_cast<int>(edd->GetDevice());
  if (deviceIndex < 0 || deviceIndex >= vtkEventDataNumberOfDevices)
  {
    return false;
  }

  auto& interaction = this->Internals->RemoteCropInteractions[deviceIndex];
  if (!interaction.Active)
  {
    return false;
  }

  const double now = vtkTimerLog::GetUniversalTime();
  if (edd->GetAction() == vtkEventDataAction::Press)
  {
    interaction.LastDepthEventTime = now;
    return true;
  }
  if (edd->GetAction() == vtkEventDataAction::Release)
  {
    interaction.Stick[0] = 0.0;
    interaction.Stick[1] = 0.0;
    interaction.LastDepthEventTime = 0.0;
    return true;
  }

  if (edd->GetInput() != vtkEventDataDeviceInput::Joystick &&
    edd->GetInput() != vtkEventDataDeviceInput::TrackPad)
  {
    return true;
  }

  const auto applyDeadZone = [](double value)
  {
    constexpr double axisDeadZone = 0.15;
    const double magnitude =
      std::clamp((std::abs(value) - axisDeadZone) / (1.0 - axisDeadZone), 0.0, 1.0);
    return std::copysign(magnitude, value);
  };
  const double* stick = edd->GetTrackPadPosition();
  interaction.Stick[0] = applyDeadZone(stick[0]);
  interaction.Stick[1] = applyDeadZone(stick[1]);
  if (interaction.LastDepthEventTime == 0.0)
  {
    interaction.LastDepthEventTime = now;
  }
  this->UpdateRemoteCropPlaneInteraction(edd);
  return true;
}

//----------------------------------------------------------------------------
std::vector<vtkAbstractWidget*> vtkPVXRInterfaceWidgets::GetRayDraggablePlanes()
{
  std::vector<vtkAbstractWidget*> planes;
  for (vtkImplicitPlaneWidget2* cropPlane : this->CropPlanes)
  {
    if (cropPlane && cropPlane->GetEnabled())
    {
      planes.push_back(cropPlane);
    }
  }
  if (this->Internals->SectionPlane && this->Internals->SectionPlane->GetEnabled())
  {
    planes.push_back(this->Internals->SectionPlane);
  }
  for (const auto& item : this->Internals->WidgetsFromParaView)
  {
    if ((vtkImplicitPlaneWidget2::SafeDownCast(item.second) ||
          vtkDisplaySizedImplicitPlaneWidget::SafeDownCast(item.second)) &&
      item.second->GetEnabled())
    {
      planes.push_back(item.second);
    }
  }
  return planes;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetSectionPlaneCallback(SectionPlaneCallback callback)
{
  this->Internals->SectionPlaneChanged = std::move(callback);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetSuppressParaViewPlaneWidget(bool suppress)
{
  this->Internals->SuppressParaViewPlaneWidget = suppress;
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::ShowSectionPlane(
  const double origin[3], const double normal[3], double size)
{
  vtkRenderer* ren = this->Helper ? this->Helper->GetRenderer() : nullptr;
  auto* renWin = ren ? vtkOpenGLRenderWindow::SafeDownCast(ren->GetVTKWindow()) : nullptr;
  if (!renWin || !renWin->GetInteractor() || size <= 0.0)
  {
    return;
  }

  auto& widget = this->Internals->SectionPlane;
  if (!widget)
  {
    // Fixed world-space wireframe plane with normal arrow (no camera-angle scaling)
    vtkNew<vtkImplicitPlaneRepresentation> rep;
    rep->SetHandleSize(15.0);
    rep->SetDrawOutline(0);
    rep->SetDrawPlane(0);
    rep->GetPlaneProperty()->SetColor(1.0, 0.6, 0.1);
    rep->GetPlaneProperty()->SetLineWidth(3.0);
    rep->GetPlaneProperty()->SetOpacity(0.75);
    rep->GetPlaneProperty()->SetRepresentationToWireframe();
    rep->GetSelectedPlaneProperty()->SetLineWidth(4.0);
    rep->GetSelectedPlaneProperty()->SetRepresentationToWireframe();
    rep->ConstrainToWidgetBoundsOff();
    rep->SetCropPlaneToBoundingBox(false);
    rep->SetPlaceFactor(1.0);
    rep->SetSnapToAxes(this->CropSnapping);

    widget = vtkSmartPointer<vtkImplicitPlaneWidget2>::New();
    widget->SetRepresentation(rep);

    widget->AddObserver(
      vtkCommand::InteractionEvent, this, &vtkPVXRInterfaceWidgets::SectionPlaneEvent);
    widget->AddObserver(
      vtkCommand::EndInteractionEvent, this, &vtkPVXRInterfaceWidgets::SectionPlaneEvent);
  }

  auto* rep = vtkImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation());
  rep->SetRenderer(ren);
  if (size != this->Internals->SectionPlaneSize)
  {
    // The plane edge is the diagonal of the placement box
    const double half = 0.5 * size / std::sqrt(3.0);
    double bounds[6] = { origin[0] - half, origin[0] + half, origin[1] - half, origin[1] + half,
      origin[2] - half, origin[2] + half };
    rep->PlaceWidget(bounds);
    this->Internals->SectionPlaneSize = size;
  }
  rep->SetOrigin(const_cast<double*>(origin));
  rep->SetNormal(const_cast<double*>(normal));

  if (!widget->GetEnabled())
  {
    widget->SetInteractor(renWin->GetInteractor());
    widget->SetCurrentRenderer(ren);
    widget->SetEnabled(1);
  }
  rep->BuildRepresentation();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SectionPlaneEvent(vtkObject*, unsigned long event, void*)
{
  vtkImplicitPlaneWidget2* widget = this->Internals->SectionPlane;
  auto* rep =
    widget ? vtkImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation()) : nullptr;
  if (rep && this->Internals->SectionPlaneChanged)
  {
    this->Internals->SectionPlaneChanged(
      rep->GetOrigin(), rep->GetNormal(), event == vtkCommand::EndInteractionEvent);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::HideSectionPlane()
{
  if (this->Internals->SectionPlane)
  {
    this->Internals->ClearInteractionForWidget(this->Internals->SectionPlane);
    this->Internals->SectionPlane->SetEnabled(0);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::ApplyClippingPlanes(vtkProp* prop)
{
  if (!prop)
  {
    return;
  }

  prop->InitPathTraversal();
  for (vtkAssemblyPath* path = prop->GetNextPath(); path; path = prop->GetNextPath())
  {
    vtkProp* leaf = path->GetLastNode()->GetViewProp();
    vtkAbstractMapper3D* mapper = nullptr;
    if (auto* actor = vtkActor::SafeDownCast(leaf))
    {
      mapper = actor->GetMapper();
    }
    else if (auto* volume = vtkVolume::SafeDownCast(leaf))
    {
      mapper = volume->GetMapper();
    }
    if (!mapper)
    {
      continue;
    }

    for (vtkImplicitPlaneWidget2* cropPlane : this->CropPlanes)
    {
      auto* representation =
        vtkImplicitPlaneRepresentation::SafeDownCast(cropPlane->GetRepresentation());
      vtkPlane* plane = representation ? representation->GetUnderlyingPlane() : nullptr;
      if (plane &&
        (!mapper->GetClippingPlanes() || !mapper->GetClippingPlanes()->IsItemPresent(plane)))
      {
        mapper->AddClippingPlane(plane);
      }
    }
    for (vtkBoxWidget2* thickCrop : this->ThickCrops)
    {
      auto* representation = vtkBoxRepresentation::SafeDownCast(thickCrop->GetRepresentation());
      if (representation)
      {
        for (int planeIndex = 0; planeIndex < 2; ++planeIndex)
        {
          vtkPlane* plane = representation->GetUnderlyingPlane(planeIndex);
          if (plane &&
            (!mapper->GetClippingPlanes() || !mapper->GetClippingPlanes()->IsItemPresent(plane)))
          {
            mapper->AddClippingPlane(plane);
          }
        }
      }
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::collabAddACropPlane(double* origin, double* normal)
{
  vtkNew<vtkImplicitPlaneRepresentation> rep;
  rep->SetHandleSize(15.0);
  rep->SetDrawOutline(0);
  rep->SetDrawPlane(0);
  rep->GetPlaneProperty()->SetColor(0.2, 0.85, 1.0);
  rep->GetPlaneProperty()->SetLineWidth(3.0);
  rep->GetPlaneProperty()->SetOpacity(0.75);
  rep->GetPlaneProperty()->SetRepresentationToWireframe();
  rep->GetSelectedPlaneProperty()->SetLineWidth(4.0);
  rep->GetSelectedPlaneProperty()->SetRepresentationToWireframe();
  rep->ConstrainToWidgetBoundsOff();
  rep->SetCropPlaneToBoundingBox(false);
  rep->SetSnapToAxes(this->CropSnapping);

  auto* ren = this->Helper->GetRenderer();
  vtkOpenGLRenderWindow* renWin = vtkOpenGLRenderWindow::SafeDownCast(ren->GetVTKWindow());

  vtkCamera* camera = ren->GetActiveCamera();
  double* fp = camera->GetFocalPoint();
  double scale = 1.0;

  auto vr_rw = vtkVRRenderWindow::SafeDownCast(renWin);
  if (vr_rw)
  {
    scale = vr_rw->GetPhysicalScale();
  }

  if (origin)
  {
    rep->SetOrigin(origin);
    double bnds[6] = { fp[0] - scale * 0.5, fp[0] + scale * 0.5, fp[1] - scale * 0.5,
      fp[1] + scale * 0.5, fp[2] - scale * 0.5, fp[2] + scale * 0.5 };
    rep->PlaceWidget(bnds);
  }
  else
  {
    // Place widget in front of camera
    double* camPos = camera->GetPosition();
    double* camDop = camera->GetDirectionOfProjection();
    double widgetOrigin[3] = { camPos[0] + scale * camDop[0], camPos[1] + scale * camDop[1],
      camPos[2] + scale * camDop[2] };
    rep->SetOrigin(widgetOrigin);

    // Define bounds for widget
    double bnds[6] = { widgetOrigin[0] - scale * 0.5, widgetOrigin[0] + scale * 0.5,
      widgetOrigin[1] - scale * 0.5, widgetOrigin[1] + scale * 0.5, widgetOrigin[2] - scale * 0.5,
      widgetOrigin[2] + scale * 0.5 };
    rep->PlaceWidget(bnds);
  }

  if (normal)
  {
    rep->SetNormal(normal);
  }
  else
  {
    rep->SetNormal(camera->GetDirectionOfProjection());
  }

  vtkNew<vtkImplicitPlaneWidget2> ps;
  this->CropPlanes.push_back(ps.Get());
  ps->Register(this);

  ps->SetRepresentation(rep.Get());
  ps->SetInteractor(renWin->GetInteractor());
  ps->SetEnabled(1);
  ps->AddObserver(vtkCommand::InteractionEvent, this, &vtkPVXRInterfaceWidgets::EventCallback);

  vtkCollectionSimpleIterator pit;
  vtkProp* prop;
  vtkAssemblyPath* path;
  for (this->Helper->GetAddedProps()->InitTraversal(pit);
       (prop = this->Helper->GetAddedProps()->GetNextProp(pit));)
  {
    for (prop->InitPathTraversal(); (path = prop->GetNextPath());)
    {
      vtkProp* aProp = path->GetLastNode()->GetViewProp();
      vtkActor* aPart = vtkActor::SafeDownCast(aProp);
      if (aPart)
      {
        if (aPart->GetMapper())
        {
          aPart->GetMapper()->AddClippingPlane(rep->GetUnderlyingPlane());
          continue;
        }
      }
      else
      {
        vtkVolume* aVol = vtkVolume::SafeDownCast(aProp);
        if (aVol)
        {
          if (aVol->GetMapper())
          {
            aVol->GetMapper()->AddClippingPlane(rep->GetUnderlyingPlane());
            continue;
          }
        }
      }
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::collabRemoveAllCropPlanes()
{
  for (auto& interaction : this->Internals->RemoteCropInteractions)
  {
    interaction = {};
  }

  for (vtkImplicitPlaneWidget2* iter : this->CropPlanes)
  {
    iter->SetEnabled(0);

    vtkImplicitPlaneRepresentation* rep =
      vtkImplicitPlaneRepresentation::SafeDownCast(iter->GetRepresentation());

    vtkCollectionSimpleIterator pit;
    vtkProp* prop;
    vtkAssemblyPath* path;
    for (this->Helper->GetAddedProps()->InitTraversal(pit);
         (prop = this->Helper->GetAddedProps()->GetNextProp(pit));)
    {
      for (prop->InitPathTraversal(); (path = prop->GetNextPath());)
      {
        vtkProp* aProp = path->GetLastNode()->GetViewProp();
        vtkActor* aPart = vtkActor::SafeDownCast(aProp);
        if (aPart)
        {
          if (aPart->GetMapper() && aPart->GetMapper()->GetClippingPlanes())
          {
            aPart->GetMapper()->RemoveClippingPlane(rep->GetUnderlyingPlane());
            continue;
          }
        }
        else
        {
          vtkVolume* aVol = vtkVolume::SafeDownCast(aProp);
          if (aVol)
          {
            if (aVol->GetMapper())
            {
              aVol->GetMapper()->RemoveClippingPlane(rep->GetUnderlyingPlane());
              continue;
            }
          }
        }
      }
    }

    iter->UnRegister(this);
  }
  this->CropPlanes.clear();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::collabRemoveAllThickCrops()
{
  for (vtkBoxWidget2* iter : this->ThickCrops)
  {
    iter->SetEnabled(0);

    vtkBoxRepresentation* rep = vtkBoxRepresentation::SafeDownCast(iter->GetRepresentation());

    vtkCollectionSimpleIterator pit;
    vtkProp* prop;
    vtkAssemblyPath* path;
    for (this->Helper->GetAddedProps()->InitTraversal(pit);
         (prop = this->Helper->GetAddedProps()->GetNextProp(pit));)
    {
      for (prop->InitPathTraversal(); (path = prop->GetNextPath());)
      {
        vtkProp* aProp = path->GetLastNode()->GetViewProp();
        vtkActor* aPart = vtkActor::SafeDownCast(aProp);
        if (aPart)
        {
          if (aPart->GetMapper())
          {
            aPart->GetMapper()->RemoveClippingPlane(rep->GetUnderlyingPlane(0));
            aPart->GetMapper()->RemoveClippingPlane(rep->GetUnderlyingPlane(1));
            continue;
          }
        }
        else
        {
          vtkVolume* aVol = vtkVolume::SafeDownCast(aProp);
          if (aVol)
          {
            if (aVol->GetMapper())
            {
              aVol->GetMapper()->RemoveClippingPlane(rep->GetUnderlyingPlane(0));
              aVol->GetMapper()->RemoveClippingPlane(rep->GetUnderlyingPlane(1));
              continue;
            }
          }
        }
      }
    }

    iter->UnRegister(this);
  }
  this->ThickCrops.clear();
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::AddAThickCrop(vtkTransform* intrans)
{
  size_t i = this->ThickCrops.size();
  this->collabAddAThickCrop(intrans);
  this->Helper->GetCollaborationClient()->UpdateThickCrop(i, this->ThickCrops[i]);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::collabAddAThickCrop(vtkTransform* intrans)
{
  vtkNew<vtkBoxRepresentation> rep;
  rep->SetHandleSize(15.0);
  rep->SetTwoPlaneMode(true);
  double bnds[6] = { -1.0, 1.0, -1.0, 1.0, -1.0, 1.0 };
  rep->PlaceWidget(bnds);

  auto* ren = this->Helper->GetRenderer();
  vtkOpenGLRenderWindow* renWin = vtkOpenGLRenderWindow::SafeDownCast(ren->GetVTKWindow());

  if (intrans)
  {
    rep->SetTransform(intrans);
  }
  else
  {
    vtkNew<vtkTransform> t;
    double scale = this->DefaultCropThickness;
    auto vr_rw = vtkVRRenderWindow::SafeDownCast(renWin);

    if (vr_rw && this->DefaultCropThickness == 0)
    {
      scale = vr_rw->GetPhysicalScale();
    }

    // Place widget in front of camera
    vtkCamera* camera = ren->GetActiveCamera();
    double* camPos = camera->GetPosition();
    double* camDop = camera->GetDirectionOfProjection();
    double widgetOrigin[3] = { camPos[0] + scale * camDop[0], camPos[1] + scale * camDop[1],
      camPos[2] + scale * camDop[2] };

    t->Translate(widgetOrigin);
    t->Scale(scale, scale, scale);
    rep->SetTransform(t);
  }

  rep->SetSnapToAxes(this->CropSnapping);

  vtkNew<vtkBoxWidget2> ps;
  this->ThickCrops.push_back(ps.Get());
  ps->Register(this);

  ps->SetRepresentation(rep.Get());
  ps->SetInteractor(renWin->GetInteractor());
  ps->SetEnabled(1);
  ps->AddObserver(vtkCommand::InteractionEvent, this, &vtkPVXRInterfaceWidgets::EventCallback);

  vtkCollectionSimpleIterator pit;
  vtkProp* prop;
  vtkAssemblyPath* path;
  for (this->Helper->GetAddedProps()->InitTraversal(pit);
       (prop = this->Helper->GetAddedProps()->GetNextProp(pit));)
  {
    for (prop->InitPathTraversal(); (path = prop->GetNextPath());)
    {
      vtkProp* aProp = path->GetLastNode()->GetViewProp();
      vtkActor* aPart = vtkActor::SafeDownCast(aProp);
      if (aPart)
      {
        if (aPart->GetMapper())
        {
          aPart->GetMapper()->AddClippingPlane(rep->GetUnderlyingPlane(0));
          aPart->GetMapper()->AddClippingPlane(rep->GetUnderlyingPlane(1));
          continue;
        }
      }
      else
      {
        vtkVolume* aVol = vtkVolume::SafeDownCast(aProp);
        if (aVol)
        {
          if (aVol->GetMapper())
          {
            aVol->GetMapper()->AddClippingPlane(rep->GetUnderlyingPlane(0));
            aVol->GetMapper()->AddClippingPlane(rep->GetUnderlyingPlane(1));
            continue;
          }
        }
      }
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::collabUpdateCropPlane(int index, double* origin, double* normal)
{
  if (static_cast<size_t>(index) >= this->CropPlanes.size())
  {
    this->collabAddACropPlane(origin, normal);
    return;
  }

  int count = 0;
  for (auto const& widget : this->CropPlanes)
  {
    if (count == index)
    {
      vtkImplicitPlaneRepresentation* rep =
        vtkImplicitPlaneRepresentation::SafeDownCast(widget->GetRepresentation());
      rep->SetNormal(normal);
      rep->SetOrigin(origin);
      return;
    }
    count++;
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::collabUpdateThickCrop(int index, double* matrix)
{
  if (static_cast<size_t>(index) >= this->ThickCrops.size())
  {
    vtkNew<vtkTransform> t;
    t->SetMatrix(matrix);
    this->collabAddAThickCrop(t);
    return;
  }

  int count = 0;
  for (auto const& widget : this->ThickCrops)
  {
    if (count == index)
    {
      vtkBoxRepresentation* rep = vtkBoxRepresentation::SafeDownCast(widget->GetRepresentation());
      vtkNew<vtkTransform> t;
      t->SetMatrix(matrix);
      rep->SetTransform(t);
      return;
    }
    count++;
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::ShowCropPlanes(bool visible)
{
  for (std::size_t i = 0; i < this->CropPlanes.size(); ++i)
  {
    if (!visible)
    {
      this->Internals->ClearInteractionForWidget(this->CropPlanes[i]);
    }
    this->CropPlanes[i]->SetEnabled(visible);
    this->Helper->GetCollaborationClient()->UpdateCropPlane(i, this->CropPlanes[i]);
  }

  for (std::size_t i = 0; i < this->ThickCrops.size(); ++i)
  {
    this->ThickCrops[i]->SetEnabled(visible);
    this->Helper->GetCollaborationClient()->UpdateThickCrop(i, this->ThickCrops[i]);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetCropSnapping(int val)
{
  this->CropSnapping = val;

  for (vtkBoxWidget2* iter : this->ThickCrops)
  {
    vtkBoxRepresentation* rep = vtkBoxRepresentation::SafeDownCast(iter->GetRepresentation());
    rep->SetSnapToAxes(this->CropSnapping);
  }
  for (vtkImplicitPlaneWidget2* iter : this->CropPlanes)
  {
    SetPlaneWidgetSnapToAxes(iter, this->CropSnapping);
  }
  SetPlaneWidgetSnapToAxes(this->Internals->SectionPlane, this->CropSnapping);
  for (const auto& item : this->Internals->WidgetsFromParaView)
  {
    SetPlaneWidgetSnapToAxes(item.second, this->CropSnapping);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SaveLocationState(vtkPVXRInterfaceHelperLocation& sd)
{
  sd.NavigationPanelVisibility = this->GetNavigationPanelVisibility();

  { // regular crops
    sd.CropPlaneStates.clear();
    for (vtkImplicitPlaneWidget2* iter : this->CropPlanes)
    {
      vtkImplicitPlaneRepresentation* rep =
        vtkImplicitPlaneRepresentation::SafeDownCast(iter->GetRepresentation());
      std::pair<std::array<double, 3>, std::array<double, 3>> data;
      rep->GetOrigin(data.first.data());
      rep->GetNormal(data.second.data());
      sd.CropPlaneStates.push_back(data);
    }
  }

  { // thick crops
    sd.ThickCropStates.clear();
    for (vtkBoxWidget2* iter : this->ThickCrops)
    {
      vtkBoxRepresentation* rep = vtkBoxRepresentation::SafeDownCast(iter->GetRepresentation());
      vtkNew<vtkTransform> t;
      rep->GetTransform(t);
      std::array<double, 16> tdata;
      std::copy(t->GetMatrix()->GetData(), t->GetMatrix()->GetData() + 16, tdata.data());
      sd.ThickCropStates.push_back(tdata);
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::MoveThickCrops(bool forward)
{
  for (size_t i = 0; i < this->ThickCrops.size(); ++i)
  {
    vtkBoxRepresentation* rep =
      vtkBoxRepresentation::SafeDownCast(this->ThickCrops[i]->GetRepresentation());
    if (forward)
    {
      rep->StepForward();
    }
    else
    {
      rep->StepBackward();
    }
    this->Helper->GetCollaborationClient()->UpdateThickCrop(i, this->ThickCrops[i]);
  }
}

//----------------------------------------------------------------------------
// used for async texture loading
void vtkPVXRInterfaceWidgets::UpdateTexture()
{
  if (this->WaitingForImage && this->ImageFuture.valid() &&
    this->ImageFuture.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    vtkOpenGLRenderer* ren = this->Helper->GetRenderer();
    ren->RemoveObserver(this->RenderObserver);
    this->WaitingForImage = false;
    vtkImageData* id = this->ImageFuture.get();
    if (id)
    {
      vtkNew<vtkTexture> texture;
      texture->InterpolateOn();
      texture->MipmapOn();
      texture->SetInputData(id);
      id->UnRegister(nullptr);
      // use constant area of 2.0 m^2
      int* dims = id->GetDimensions();
      double xsize = sqrt(2.0 * dims[0] / dims[1]);
      double ysize = 2.0 / xsize;
      this->Internals->ImagePlane->SetOrigin(-xsize * 0.5, -ysize * 0.5, 0.0);
      this->Internals->ImagePlane->SetPoint1(xsize * 0.5, -ysize * 0.5, 0.0);
      this->Internals->ImagePlane->SetPoint2(-xsize * 0.5, ysize * 0.5, 0.0);
      this->Internals->ImageActor->SetTexture(texture);
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::ShowBillboard(
  const std::string& text, bool updatePosition, std::string const& textureFile)
{
  vtkOpenGLRenderer* ren = this->Helper->GetRenderer();
  vtkOpenGLRenderWindow* renWin = vtkOpenGLRenderWindow::SafeDownCast(ren->GetVTKWindow());
  if (!renWin || !ren)
  {
    return;
  }

  vtkVRRenderWindow* vr_rw = vtkVRRenderWindow::SafeDownCast(renWin);

  double orient[3];
  double tpos[3];
  if (updatePosition)
  {
    double vr[3];
    double* vup;
    double scale = 1.0;
    if (vr_rw)
    {
      vr_rw->UpdateHMDMatrixPose();
      vup = vr_rw->GetPhysicalViewUp();
      scale = vr_rw->GetPhysicalScale();
    }
    else
    {
      vup = ren->GetActiveCamera()->GetViewUp();
      scale = ren->GetActiveCamera()->GetDistance();
    }
    double dop[3];
    ren->GetActiveCamera()->GetDirectionOfProjection(dop);

    // dtmp is dop but orthogonal to vup
    double dtmp[3];
    double vupdot = vtkMath::Dot(dop, vup);
    if (fabs(vupdot) < 0.999)
    {
      dtmp[0] = dop[0] - vup[0] * vupdot;
      dtmp[1] = dop[1] - vup[1] * vupdot;
      dtmp[2] = dop[2] - vup[2] * vupdot;
      vtkMath::Normalize(dtmp);
    }
    else
    {
      // just rotate vup by 90 degress on X then Y
      // that will give us an orthogonal vector.
      dtmp[0] = vup[2];
      dtmp[1] = vup[0];
      dtmp[2] = vup[1];
    }
    vtkMath::Cross(dtmp, vup, vr);
    vtkNew<vtkMatrix4x4> rot;
    for (int i = 0; i < 3; ++i)
    {
      rot->SetElement(0, i, vr[i]);
      rot->SetElement(1, i, vup[i]);
      rot->SetElement(2, i, -dtmp[i]);
    }
    rot->Transpose();
    vtkTransform::GetOrientation(orient, rot);
    this->Internals->TextActor3D->SetOrientation(orient);
    this->Internals->TextActor3D->RotateY(-60.0);
    this->Internals->TextActor3D->RotateX(-10.0);

    double bbPos[3] = { 0.7, 0.9, -0.4 };
    ren->GetActiveCamera()->GetPosition(tpos);
    tpos[0] += (bbPos[0] * scale * dop[0] + bbPos[1] * scale * vr[0] + bbPos[2] * scale * vup[0]);
    tpos[1] += (bbPos[0] * scale * dop[1] + bbPos[1] * scale * vr[1] + bbPos[2] * scale * vup[1]);
    tpos[2] += (bbPos[0] * scale * dop[2] + bbPos[1] * scale * vr[2] + bbPos[2] * scale * vup[2]);
    this->Internals->TextActor3D->SetPosition(tpos);
    // scale should cover 10% of FOV
    double fov = ren->GetActiveCamera()->GetViewAngle();
    double tsize = 0.1 * 2.0 * atan(fov * 0.5); // 10% of fov
    tsize /= 200.0;                             // about 200 pixel texture map
    tsize *= scale;
    this->Internals->TextActor3D->SetScale(tsize, tsize, tsize);

    double iaPos[3] = { 1.0, 0.0, -0.3 };
    ren->GetActiveCamera()->GetPosition(tpos);
    tpos[0] += (iaPos[0] * scale * dop[0] + iaPos[1] * scale * vr[0] + iaPos[2] * scale * vup[0]);
    tpos[1] += (iaPos[0] * scale * dop[1] + iaPos[1] * scale * vr[1] + iaPos[2] * scale * vup[1]);
    tpos[2] += (iaPos[0] * scale * dop[2] + iaPos[1] * scale * vr[2] + iaPos[2] * scale * vup[2]);
    this->Internals->ImageActor->SetOrientation(orient);
    this->Internals->ImageActor->RotateX(-10.0);
    this->Internals->ImageActor->SetPosition(tpos);
    this->Internals->ImageActor->SetScale(scale, scale, scale);
  }

  this->Internals->TextActor3D->SetInput(text.c_str());
  ren->AddActor(this->Internals->TextActor3D);

  this->Internals->TextActor3D->ForceOpaqueOn();
  vtkTextProperty* prop = this->Internals->TextActor3D->GetTextProperty();
  prop->SetFrame(1);
  prop->SetFrameColor(1.0, 1.0, 1.0);
  prop->SetBackgroundOpacity(1.0);
  prop->SetBackgroundColor(0.0, 0.0, 0.0);
  prop->SetFontSize(14);

  if (!textureFile.empty())
  {
    // is it a file reference?
    if (!strncmp(textureFile.c_str(), "file://", 7))
    {
      std::string fname = (textureFile.c_str() + 7);

      // handle non standard \\c:\ format?
      if (fname.size() >= 5 && fname[0] == '\\' && fname[1] == '\\' && std::isalpha(fname[2]) &&
        fname[3] == ':' && fname[4] == '\\')
      {
        fname = fname.substr(2);
      }

      vtkNew<vtkJPEGReader> rdr;
      if (rdr->CanReadFile(textureFile.c_str() + 7))
      {
        vtkNew<vtkTexture> texture;
        rdr->SetFileName(textureFile.c_str() + 7);
        texture->SetInputConnection(rdr->GetOutputPort());
        rdr->Update();

        texture->InterpolateOn();
        texture->MipmapOn();

        // use constant area of 2.0 m^2
        int* dims = texture->GetInput()->GetDimensions();
        double xsize = sqrt(2.0 * dims[0] / dims[1]);
        double ysize = 2.0 / xsize;
        this->Internals->ImagePlane->SetOrigin(-xsize * 0.5, -ysize * 0.5, 0.0);
        this->Internals->ImagePlane->SetPoint1(xsize * 0.5, -ysize * 0.5, 0.0);
        this->Internals->ImagePlane->SetPoint2(-xsize * 0.5, ysize * 0.5, 0.0);

        this->Internals->ImageActor->SetTexture(texture);

        ren->AddActor(this->Internals->ImageActor);
      }
    }

// is it a http reference
#if XRINTERFACE_HAS_IMAGO_SUPPORT
    {
      bool success = false;
      if (!strncmp(textureFile.c_str(), "http", 4))
      {
        success = this->Internals->ImagoLoader->GetHttpImage(textureFile, this->ImageFuture);
      }
      if (!strncmp(textureFile.c_str(), "holeid:", 7))
      {
        success = this->Internals->ImagoLoader->GetImage(textureFile, this->ImageFuture);
      }

      if (success)
      {
        this->Internals->ImageActor->SetTexture(nullptr);
        this->Internals->ImagePlane->SetOrigin(-0.2, -0.002, 0.0);
        this->Internals->ImagePlane->SetPoint1(0.2, -0.002, 0.0);
        this->Internals->ImagePlane->SetPoint2(-0.2, 0.002, 0.0);
        this->WaitingForImage = true;
        this->RenderObserver =
          ren->AddObserver(vtkCommand::StartEvent, this, &vtkPVXRInterfaceWidgets::UpdateTexture);

        ren->AddActor(this->Internals->ImageActor);
      }
    }
#endif
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::HideBillboard()
{
  this->Helper->GetRenderer()->RemoveActor(this->Internals->TextActor3D);
  this->Helper->GetRenderer()->RemoveActor(this->Internals->ImageActor);
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::HasCellImage(vtkStringArray* sa, vtkIdType currCell)
{
  const std::string& svalue = sa->GetValue(currCell);
  if (!strncmp(svalue.c_str(), "file://", 7))
  {
    return true;
  }
  if (!strncmp(svalue.c_str(), "http", 4))
  {
    return true;
  }
  return false;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::FindCellImage(
  vtkDataSetAttributes* celld, vtkIdType currCell, std::string& image)
{
  image = "";

  vtkStringArray* sa = nullptr;
  vtkIdType numcd = celld->GetNumberOfArrays();

  // first check for a file: or http: column
  for (vtkIdType i = 0; i < numcd; ++i)
  {
    vtkAbstractArray* aa = celld->GetAbstractArray(i);
    if (aa && aa->GetName())
    {
      sa = vtkStringArray::SafeDownCast(aa);
      if (sa)
      {
        if (this->HasCellImage(sa, currCell))
        {
          image = sa->GetValue(currCell);
          return true;
        }
      }
    }
  }

  // second check for a holeid and depth
  for (vtkIdType i = 0; i < numcd; ++i)
  {
    vtkAbstractArray* aa = celld->GetAbstractArray(i);
    if (aa && aa->GetName())
    {
      std::string fname = aa->GetName();
      sa = vtkStringArray::SafeDownCast(aa);
      if (sa)
      {
        std::transform(fname.begin(), fname.end(), fname.begin(),
          [](unsigned char c) -> unsigned char { return std::tolower(c); });
        if (fname == "hole_id" || fname == "holeid" || fname == "dhid")
        {
          image = "holeid:de=";
          image += sa->GetValue(currCell);
        }
      }
    }
  }

  if (image.empty())
  {
    return false;
  }

  // find a depth
  for (vtkIdType i = 0; i < numcd; ++i)
  {
    vtkAbstractArray* aa = celld->GetAbstractArray(i);
    if (aa && aa->GetName())
    {
      vtkDataArray* da = vtkDataArray::SafeDownCast(aa);
      if (da)
      {
        std::string fname = aa->GetName();
        std::transform(fname.begin(), fname.end(), fname.begin(),
          [](unsigned char c) -> unsigned char { return std::tolower(c); });
        if (fname == "from")
        {
          image += "&dp=";
          image += vtk::to_string(da->GetComponent(currCell, 0));
          return true;
        }
      }
    }
  }

  return false;
}

//----------------------------------------------------------------------------
bool vtkPVXRInterfaceWidgets::IsCellImageDifferent(
  std::string const& oldimg, std::string const& newimg)
{
  // if one is empty when the other is not return quickly
  if (oldimg.empty() && !newimg.empty())
  {
    return true;
  }
  if (newimg.empty() && !oldimg.empty())
  {
    return true;
  }
  // if they are exactly equal return quickly
  if (oldimg == newimg)
  {
    return false;
  }

  // at this point we know they are different, non empty strings

  // for file: links we just do a string compare
  if (!strncmp(newimg.c_str(), "file://", 7))
  {
    return oldimg != newimg;
  }

// deal with http and holeid: style values
#if XRINTERFACE_HAS_IMAGO_SUPPORT
  return this->Internals->ImagoLoader->IsCellImageDifferent(oldimg, newimg);
#else
  return oldimg != newimg;
#endif
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::MoveToNextImage()
{
  // find the intersection with the image actor
  vtkEventDataDevice3D* edd = this->LastEventData->GetAsEventDataDevice3D();
  if (!edd)
  {
    this->Internals->PreviousPickedRepresentation = nullptr;
    this->Internals->PreviousPickedDataSet = nullptr;
    return;
  }

  vtkVector3d rpos;
  edd->GetWorldPosition(rpos.GetData());
  vtkVector3d rdir;
  edd->GetWorldDirection(rdir.GetData());

  vtkNew<vtkMatrix4x4> mat4;
  this->Internals->ImageActor->GetMatrix(mat4);

  // compute plane basis
  double originWC[4];
  double point1WC[4];
  double point2WC[4];
  double tmp[4];
  tmp[3] = 1.0;
  this->Internals->ImagePlane->GetOrigin(tmp);
  mat4->MultiplyPoint(tmp, originWC);
  this->Internals->ImagePlane->GetPoint1(tmp);
  mat4->MultiplyPoint(tmp, point1WC);
  this->Internals->ImagePlane->GetPoint2(tmp);
  mat4->MultiplyPoint(tmp, point2WC);

  // now we have the points all in WC create a coord system
  // with X being along the X axis of the plane
  // XZ containing the ray position and Y perp
  vtkVector3d originPos(originWC);
  vtkVector3d point1Pos(point1WC);
  vtkVector3d point2Pos(point2WC);

  vtkVector3d dirx = point1Pos - originPos;
  dirx.Normalize();
  vtkVector3d diry = point2Pos - originPos;
  diry.Normalize();
  vtkVector3d plane = dirx.Cross(diry);

  // intersect the ray with the plane
  double factor = plane.Dot(rdir);
  double offset = -plane.Dot(rpos - originPos) / factor;
  vtkVector3d intersect = rpos + rdir * offset;

  double xpos = dirx.Dot(intersect - originPos) / (point1Pos - originPos).Norm();
  double ypos = diry.Dot(intersect - originPos) / (point2Pos - originPos).Norm();

  double value = (fabs(xpos - 0.5) * (point1Pos - originPos).Norm() >
                   fabs(ypos - 0.5) * (point2Pos - originPos).Norm())
    ? xpos
    : 1.0 - ypos;

  // now move up or down the list of cells to the next different image
  // this only works for polylines, find the line with the cell, then navigate up or down
  vtkPolyData* pd = vtkPolyData::SafeDownCast(this->Internals->LastPickedDataSet);
  if (!pd)
  {
    return;
  }

  std::string lastImage;
  vtkDataSetAttributes* celld = pd->GetCellData();
  vtkIdType cid = this->Internals->LastPickedCellId;

  vtkIdType numCells = pd->GetNumberOfCells();
  vtkIdType currCell = cid;
  bool found = false;
  this->FindCellImage(celld, currCell, lastImage);

  // now move forward or back to find the next new image
  int step = (value < 0.5 ? -1 : 1);
  while (!found && currCell + step < numCells && currCell + step >= 0)
  {
    currCell += step;
    std::string nextImage;
    this->FindCellImage(celld, currCell, nextImage);
    if (this->IsCellImageDifferent(lastImage, nextImage))
    {
      found = true;
    }
  }

  if (!found)
  {
    return;
  }

  this->Internals->LastPickedCellId = currCell;
  this->UpdateBillboard(false);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::MoveToNextCell()
{
  // find the intersection with the image actor
  vtkEventDataDevice3D* edd = this->LastEventData->GetAsEventDataDevice3D();
  if (!edd)
  {
    this->Internals->PreviousPickedRepresentation = nullptr;
    this->Internals->PreviousPickedDataSet = nullptr;
    return;
  }

  vtkVector3d rpos;
  edd->GetWorldPosition(rpos.GetData());
  vtkVector3d rdir;
  edd->GetWorldDirection(rdir.GetData());

  vtkNew<vtkMatrix4x4> mat4;
  this->Internals->TextActor3D->GetMatrix(mat4);

  // compute plane basis
  double origin[4]{ 0.0, 0.0, 0.0, 1.0 };
  double originWC[4];
  double point1[4]{ 200.0, 0.0, 0.0, 1.0 };
  double point1WC[4];
  mat4->MultiplyPoint(origin, originWC);
  mat4->MultiplyPoint(point1, point1WC);

  // now we have the points all in WC create a coord system
  // with X being along the X axis of the plane
  // XZ containing the ray position and Y perp
  vtkVector3d ipos(originWC);
  vtkVector3d idir(point1WC);

  vtkVector3d dirx = idir - ipos;
  dirx.Normalize();
  vtkVector3d dirz = rpos - ipos;
  dirz.Normalize();

  vtkVector3d plane = dirz.Cross(dirx);
  plane.Normalize();
  dirz = dirx.Cross(plane);
  dirz.Normalize();

  // remove the Y axis from the ray dir
  rdir = rdir - plane * rdir.Dot(plane);
  rdir.Normalize();

  // compute the intersection point
  double t = -dirz.Dot(rpos - ipos) / rdir.Dot(dirz);
  vtkVector3d intersect = rpos + rdir * t;

  double value = (intersect - ipos).Norm() / (idir - ipos).Norm();

  // now move up or down the list of cells to the next different image
  // this only works for polylines, find the line with the cell, then navigate up or down
  vtkPolyData* pd = vtkPolyData::SafeDownCast(this->Internals->LastPickedDataSet);
  if (!pd)
  {
    return;
  }

  vtkIdType cid = this->Internals->LastPickedCellId;
  vtkIdType numCells = pd->GetNumberOfCells();
  vtkIdType currCell = cid;

  // now move forward or back to find the next new image
  int step = (value < 0.5 ? -1 : 1);
  if (currCell + step >= numCells || currCell + step < 0)
  {
    return;
  }

  this->Internals->LastPickedCellId = currCell + step;
  this->UpdateBillboard(false);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::UpdateBillboard(bool updatePosition)
{
  vtkCellData* celld = this->Internals->LastPickedDataSet->GetCellData();
  vtkIdType aid = this->Internals->LastPickedCellId;
  vtkCell* cell = this->Internals->LastPickedDataSet->GetCell(aid);

  // update the billboard with information about this data
  std::ostringstream toString;
  double p1[6];
  cell->GetBounds(p1);
  double pos[3] = { 0.5 * (p1[1] + p1[0]), 0.5 * (p1[3] + p1[2]), 0.5 * (p1[5] + p1[4]) };
  toString << "\n Cell Center (Device): " << pos[0] << ", " << pos[1] << ", " << pos[2] << " \n";
  vtkMatrix4x4* pmat = this->Internals->LastPickedProp->GetMatrix();
  double wpos[4];
  wpos[0] = pos[0];
  wpos[1] = pos[1];
  wpos[2] = pos[2];
  wpos[3] = 1.0;
  pmat->MultiplyPoint(wpos, wpos);
  toString << " Cell Center (World): " << wpos[0] << ", " << wpos[1] << ", " << wpos[2] << " \n";

  std::string textureFile;

  vtkIdType numcd = celld->GetNumberOfArrays();

  // watch for image file names
  this->FindCellImage(celld, aid, textureFile);
  for (vtkIdType i = 0; i < numcd; ++i)
  {
    vtkAbstractArray* aa = celld->GetAbstractArray(i);
    if (aa && aa->GetName())
    {
      toString << " " << aa->GetName() << ": ";
      vtkStringArray* sa = vtkStringArray::SafeDownCast(aa);
      if (sa)
      {
        std::string svalue = sa->GetValue(aid);
        toString << svalue << " \n";
      }
      vtkDataArray* da = vtkDataArray::SafeDownCast(aa);
      if (da)
      {
        int nc = da->GetNumberOfComponents();
        for (int ci = 0; ci < nc; ++ci)
        {
          toString << da->GetComponent(aid, ci) << " ";
        }
        toString << "\n";
      }
    }
  }

  // check to see if we have selected a range of data from
  // the same dataset.
  vtkAbstractArray* holeid = celld->GetAbstractArray("Hole_ID");
  vtkDataArray* fromArray = celld->GetArray("from");
  vtkDataArray* toArray = celld->GetArray("to");
  vtkDataArray* validArray1 = celld->GetArray("vtkCompositingValid");
  vtkDataArray* validArray2 = celld->GetArray("vtkConversionValid");
  if (holeid && fromArray && toArray && validArray1 && validArray2 &&
    this->Internals->PreviousPickedRepresentation == this->Internals->LastPickedRepresentation &&
    this->Internals->PreviousPickedDataSet == this->Internals->LastPickedDataSet)
  {
    // ok same dataset, lets see if we have composite results
    vtkVariant hid1 = holeid->GetVariantValue(aid);
    vtkVariant hid2 = holeid->GetVariantValue(this->Internals->PreviousPickedCellId);
    if (hid1 == hid2)
    {
      toString << "\n Composite results:\n";
      double totDist = 0;
      double fromEnd = fromArray->GetTuple1(aid);
      double toEnd = toArray->GetTuple1(aid);
      double fromEnd2 = fromArray->GetTuple1(this->Internals->PreviousPickedCellId);
      double toEnd2 = toArray->GetTuple1(this->Internals->PreviousPickedCellId);
      fromEnd = std::min(fromEnd, fromEnd2);
      toEnd = std::max(toEnd, toEnd2);
      toString << " From: " << fromEnd << " To: " << toEnd << " \n";

      // OK for each cell that is between from and to
      // and part of the same hid, accumulate the numeric data
      for (vtkIdType i = 0; i < numcd; ++i)
      {
        bool insertedCells = false;
        vtkDataArray* da = vtkDataArray::SafeDownCast(celld->GetAbstractArray(i));
        if (da && da->GetName() && strcmp("vtkCompositingValid", da->GetName()) != 0 &&
          strcmp("vtkConversionValid", da->GetName()) != 0 && da != fromArray && da != toArray)
        {
          // for each cell
          totDist = 0;
          int nc = da->GetNumberOfComponents();
          double* result = new double[nc];
          for (int ci = 0; ci < nc; ++ci)
          {
            result[ci] = 0.0;
          }
          for (vtkIdType cidx = 0; cidx < da->GetNumberOfTuples(); ++cidx)
          {
            vtkVariant hid3 = holeid->GetVariantValue(cidx);
            double fromV = fromArray->GetTuple1(cidx);
            double toV = toArray->GetTuple1(cidx);
            double valid1 = validArray1->GetTuple1(cidx);
            double valid2 = validArray2->GetTuple1(cidx);
            if (hid3 == hid1 && fromV >= fromEnd && toV <= toEnd)
            {
              if (!insertedCells)
              {
                this->Internals->SelectedCells.push_back(cidx);
              }
              if (valid1 != 0 && valid2 != 0)
              {
                double dist = toV - fromV;
                for (int ci = 0; ci < nc; ++ci)
                {
                  result[ci] += dist * da->GetComponent(cidx, ci);
                }
                totDist += dist;
              }
            }
          }
          insertedCells = true;
          toString << " " << da->GetName() << ": ";
          for (int ci = 0; ci < nc; ++ci)
          {
            toString << result[ci] / totDist << " \n";
          }
        }
      }
      toString << " TotalDistance: " << totDist << " \n";
    }
  }

  toString << "\n";

  vtkOpenGLRenderer* ren = this->Helper->GetRenderer();
  vtkOpenGLRenderWindow* renWin = vtkOpenGLRenderWindow::SafeDownCast(ren->GetVTKWindow());

  std::vector<std::string> cvals;
  cvals.push_back(toString.str());
  cvals.emplace_back(updatePosition ? "true" : "false");
  cvals.push_back(textureFile);
  this->Helper->GetCollaborationClient()->ShowBillboard(cvals);
  this->ShowBillboard(toString.str(), updatePosition, textureFile);
  auto style = renWin->GetInteractor()
    ? vtkVRInteractorStyle::SafeDownCast(renWin->GetInteractor()->GetInteractorStyle())
    : nullptr;
  if (style)
  {
    style->ShowPickCell(cell, vtkProp3D::SafeDownCast(this->Internals->LastPickedProp));
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::SetEditableFieldValue(std::string value)
{
  this->Helper->GetEditableField();

  if (!this->Internals->LastPickedDataSet || !this->Internals->LastPickedDataSet->GetCellData())
  {
    vtkErrorMacro("no last picked dataset to edit or no cell data on last picked dataset.");
    return;
  }

  vtkAbstractArray* array = this->Internals->LastPickedDataSet->GetCellData()->GetAbstractArray(
    this->EditableField.c_str());

  if (!array)
  {
    vtkErrorMacro("array named " << this->EditableField << " not found in cell data.");
    return;
  }

  if (this->Internals->LastPickedCellId < 0 ||
    this->Internals->LastPickedCellId >= array->GetNumberOfTuples())
  {
    vtkErrorMacro("last picked cell id is outside the number of cellls in the edit field.");
    return;
  }

  vtkStringArray* sarray = vtkStringArray::SafeDownCast(array);
  if (sarray)
  {
    for (vtkIdType cidx : this->Internals->SelectedCells)
    {
      sarray->SetValue(cidx, value);
    }
  }
  else
  {
    vtkDataArray* darray = vtkDataArray::SafeDownCast(array);
    if (darray)
    {
      double d1;
      VTK_FROM_CHARS_IF_ERROR_RETURN(value, d1, );
      for (vtkIdType cidx : this->Internals->SelectedCells)
      {
        darray->SetTuple1(cidx, d1);
      }
    }
  }

  array->Modified();
  this->Internals->LastPickedDataSet->Modified();
  this->Internals->LastPickedRepresentation->Modified();

  // find the matching repr
  vtkSMPropertyHelper helper(this->Helper->GetSMView(), "Representations");
  for (unsigned int i = 0; i < helper.GetNumberOfElements(); i++)
  {
    vtkSMRepresentationProxy* repr2 = vtkSMRepresentationProxy::SafeDownCast(helper.GetAsProxy(i));
    if (repr2)
    {
      if (vtkPVDataRepresentation::SafeDownCast(repr2->GetClientSideObject())
            ->GetRenderedDataObject(0) ==
        this->Internals->LastPickedRepresentation->GetRenderedDataObject(0))
      {
        vtkSMPropertyHelper helper2(repr2, "Input");
        vtkSMSourceProxy* source = vtkSMSourceProxy::SafeDownCast(helper2.GetAsProxy());

        source->MarkDirty(source);
        source->UpdateSelfAndAllInputs();
        source->UpdatePipeline();
        repr2->UpdateSelfAndAllInputs();
        repr2->UpdatePipeline();
        this->Helper->SetNeedStillRender(true);
        break;
      }
    }
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::HandlePickEvent(vtkObject*, void* calldata)
{
  this->Internals->SelectedCells.clear();
  this->HideBillboard();
  this->Helper->GetCollaborationClient()->HideBillboard();

  vtkSelection* sel = vtkSelection::SafeDownCast(reinterpret_cast<vtkObjectBase*>(calldata));

  if (!sel || sel->GetNumberOfNodes() == 0)
  {
    this->Internals->PreviousPickedRepresentation = nullptr;
    this->Internals->PreviousPickedDataSet = nullptr;
    return;
  }

  // for multiple nodes which one do we use?
  vtkSelectionNode* node = sel->GetNode(0);
  vtkProp3D* prop = vtkProp3D::SafeDownCast(node->GetProperties()->Get(vtkSelectionNode::PROP()));

  // if the selection is the image actor?
  if (prop == this->Internals->ImageActor)
  {
    this->MoveToNextImage();
    return;
  }

  if (prop == this->Internals->TextActor3D)
  {
    this->MoveToNextCell();
    return;
  }

  auto* view = vtkPVRenderView::SafeDownCast(this->Helper->GetSMView()->GetClientSideView());
  vtkPVDataRepresentation* repr = FindRepresentation(prop, view);
  if (!repr)
  {
    return;
  }
  this->Internals->PreviousPickedRepresentation = this->Internals->LastPickedRepresentation;
  this->Internals->LastPickedRepresentation = repr;

  vtkDataObject* dobj = repr->GetInput();
  node->GetProperties()->Set(vtkSelectionNode::SOURCE(), repr);

  vtkCompositeDataSet* cds = vtkCompositeDataSet::SafeDownCast(dobj);
  vtkDataSet* ds = nullptr;
  // handle composite datasets
  if (cds)
  {
    vtkIdType cid = node->GetProperties()->Get(vtkSelectionNode::COMPOSITE_INDEX());
    vtkNew<vtkDataObjectTreeIterator> iter;
    iter->SetDataSet(cds);
    iter->SkipEmptyNodesOn();
    iter->SetVisitOnlyLeaves(1);
    iter->InitTraversal();
    while (iter->GetCurrentFlatIndex() != cid && !iter->IsDoneWithTraversal())
    {
      iter->GoToNextItem();
    }
    if (iter->GetCurrentFlatIndex() == cid)
    {
      ds = vtkDataSet::SafeDownCast(iter->GetCurrentDataObject());
    }
  }
  else
  {
    ds = vtkDataSet::SafeDownCast(dobj);
  }
  if (!ds)
  {
    return;
  }

  // get the picked cell
  vtkIdTypeArray* ids = vtkArrayDownCast<vtkIdTypeArray>(node->GetSelectionList());
  if (ids == nullptr)
  {
    return;
  }
  vtkIdType aid = ids->GetComponent(0, 0);

  this->Internals->PreviousPickedDataSet = this->Internals->LastPickedDataSet;
  this->Internals->LastPickedDataSet = ds;
  this->Internals->PreviousPickedCellId = this->Internals->LastPickedCellId;
  this->Internals->LastPickedCellId = aid;
  this->Internals->SelectedCells.push_back(aid);
  this->Internals->LastPickedProp = prop;
  this->UpdateBillboard(true);
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::Quit()
{
  // the section plane widget is bound to the XR interactor which goes away
  if (this->Internals->SectionPlane)
  {
    this->Internals->ClearInteractionForWidget(this->Internals->SectionPlane);
    this->Internals->SectionPlane->SetEnabled(0);
    this->Internals->SectionPlane = nullptr;
    this->Internals->SectionPlaneSize = 0.0;
  }

  // remove any widgets that are no longer in ParaView
  for (auto it = this->Internals->WidgetsFromParaView.begin();
       it != this->Internals->WidgetsFromParaView.end();)
  {
    this->Internals->ClearInteractionForWidget(it->second);
    it->second->SetEnabled(0);
    it->second->Delete();
    it = this->Internals->WidgetsFromParaView.erase(it);
  }
}

//----------------------------------------------------------------------------
void vtkPVXRInterfaceWidgets::UpdateWidgetsFromParaView()
{
  // do a mark approach to find any widgets that have been removed
  std::set<vtkSMProxy*> found;

  // look for new widgets
  vtkSMPropertyHelper helper(this->Helper->GetSMView(), "HiddenRepresentations");
  for (unsigned int i = 0; i < helper.GetNumberOfElements(); i++)
  {
    vtkSMProxy* repr = helper.GetAsProxy(i);
    if (!repr)
    {
      continue;
    }

    auto* widgetRep = vtk3DWidgetRepresentation::SafeDownCast(repr->GetClientSideObject());
    if (!widgetRep)
    {
      continue;
    }

    double pvOrigin[3] = {};
    double pvNormal[3] = { 1.0, 0.0, 0.0 };
    double pvBounds[6] = {};
    bool hasBounds = false;
    vtkMTimeType pvMTime = 0;
    bool visible = false;
    if (!GetParaViewPlaneInfo(widgetRep, pvOrigin, pvNormal, pvBounds, hasBounds, pvMTime, visible) ||
      !visible || this->Internals->SuppressParaViewPlaneWidget)
    {
      continue;
    }

    // mark it
    found.insert(repr);

    // if we already know about this widgetRep then continue
    auto idx = this->Internals->WidgetsFromParaView.find(repr);
    if (idx != this->Internals->WidgetsFromParaView.end())
    {
      continue;
    }

    // We have a new widget in ParaView, create a matching XR widget using its
    // original visuals so there is a single interactive plane.
    auto* ren = this->Helper->GetRenderer();
    vtkOpenGLRenderWindow* renWin = vtkOpenGLRenderWindow::SafeDownCast(ren->GetVTKWindow());
    double placeBounds[6] = {};
    if (hasBounds)
    {
      std::copy(pvBounds, pvBounds + 6, placeBounds);
    }
    else
    {
      double scale = 1.0;
      double* fp = ren->GetActiveCamera()->GetFocalPoint();
      if (auto* vr_rw = vtkVRRenderWindow::SafeDownCast(renWin))
      {
        scale = vr_rw->GetPhysicalScale();
      }
      placeBounds[0] = fp[0] - scale * 0.5;
      placeBounds[1] = fp[0] + scale * 0.5;
      placeBounds[2] = fp[1] - scale * 0.5;
      placeBounds[3] = fp[1] + scale * 0.5;
      placeBounds[4] = fp[2] - scale * 0.5;
      placeBounds[5] = fp[2] + scale * 0.5;
    }

    // Use fixed-world-size vtkImplicitPlaneWidget2 in XR (no camera-angle scaling)
    // while preserving the ParaView widget's original colors.
    vtkNew<vtkImplicitPlaneRepresentation> rep;
    if (auto* pvImpRep =
          vtkImplicitPlaneRepresentation::SafeDownCast(widgetRep->GetRepresentation()))
    {
      CopyImplicitPlaneAppearance(pvImpRep, rep, this->GetCropSnapping());
    }
    else
    {
      rep->SetHandleSize(15.0);
      rep->SetDrawOutline(0);
      rep->GetPlaneProperty()->SetOpacity(0.01);
      rep->ConstrainToWidgetBoundsOff();
      rep->SetCropPlaneToBoundingBox(false);
      rep->SetPlaceFactor(1.0);
      rep->SetSnapToAxes(this->GetCropSnapping());
      if (auto* pvDsRep = vtkDisplaySizedImplicitPlaneRepresentation::SafeDownCast(
            widgetRep->GetRepresentation()))
      {
        rep->SetHandleColor(pvDsRep->GetEdgesProperty()->GetColor());
        rep->SetInteractionColor(pvDsRep->GetSelectedPlaneProperty()->GetColor());
        rep->SetEdgeColor(pvDsRep->GetEdgesProperty()->GetColor());
      }
    }

    rep->SetRenderer(ren);
    rep->PlaceWidget(placeBounds);
    rep->SetOrigin(pvOrigin);
    rep->SetNormal(pvNormal);

    vtkNew<vtkImplicitPlaneWidget2> ps;
    ps->Register(this);
    ps->SetRepresentation(rep.Get());
    ps->SetInteractor(renWin->GetInteractor());
    ps->SetCurrentRenderer(ren);
    ps->SetEnabled(1);
    rep->BuildRepresentation();
    this->Internals->WidgetsFromParaView[repr] = ps;
  }

#if PARAVIEW_USE_QTWEBENGINE
  // look for new widgets
  vtkSMPropertyHelper helper2(this->Helper->GetSMView(), "Representations");
  for (unsigned int i = 0; i < helper2.GetNumberOfElements(); i++)
  {
    vtkSMProxy* repr = helper2.GetAsProxy(i);
    if (!repr)
    {
      continue;
    }

    auto* widgetRep = vtkWebPageRepresentation::SafeDownCast(repr->GetClientSideObject());
    if (!widgetRep)
    {
      continue;
    }

    auto* pvwidget =
      vtkQWidgetWidget::SafeDownCast(widgetRep->GetTextWidgetRepresentation()->GetWidget());
    if (!pvwidget)
    {
      continue;
    }

    vtkQWidgetRepresentation* pvrep =
      vtkQWidgetRepresentation::SafeDownCast(pvwidget->GetRepresentation());
    if (!pvrep || !pvrep->GetVisibility())
    {
      continue;
    }

    // mark it
    found.insert(repr);

    // if we already know about this widgetRep then continue
    auto idx = this->Internals->WidgetsFromParaView.find(repr);
    if (idx != this->Internals->WidgetsFromParaView.end())
    {
      continue;
    }

    // we have a new widget in ParaView, create a copy in the VR window
    // so we can interact with it in VR
    auto* ps = widgetRep->GetDuplicateWidget();
    auto* ren = this->Helper->GetRenderer();
    vtkOpenGLRenderWindow* renWin = vtkOpenGLRenderWindow::SafeDownCast(ren->GetVTKWindow());
    ps->Register(this);
    ps->SetInteractor(renWin->GetInteractor());
    ps->SetEnabled(1);
    this->Internals->WidgetsFromParaView[repr] = ps;
  }
#endif

  // remove any widgets that are no longer in ParaView
  // and update origin and normal between any that are still there
  for (auto it = this->Internals->WidgetsFromParaView.begin();
       it != this->Internals->WidgetsFromParaView.end();)
  {
    if (found.find(it->first) == found.end())
    {
      this->Internals->ClearInteractionForWidget(it->second);
      it->second->SetEnabled(0);
      it->second->Delete();
      it = this->Internals->WidgetsFromParaView.erase(it);
    }
    else
    {
      auto* widgetRep = vtk3DWidgetRepresentation::SafeDownCast(it->first->GetClientSideObject());
      if (widgetRep)
      {
        double pvOrigin[3] = {};
        double pvNormal[3] = {};
        double pvBounds[6] = {};
        bool hasBounds = false;
        vtkMTimeType pvMTime = 0;
        bool visible = false;
        double repOrigin[3] = {};
        double repNormal[3] = {};
        if (GetParaViewPlaneInfo(widgetRep, pvOrigin, pvNormal, pvBounds, hasBounds, pvMTime, visible) &&
          GetXRPlaneOriginNormal(it->second, repOrigin, repNormal))
        {
          if (vtkMath::Distance2BetweenPoints(pvOrigin, repOrigin) > 1e-12 ||
            vtkMath::Distance2BetweenPoints(pvNormal, repNormal) > 1e-12)
          {
            const bool isBeingDraggedInXR = std::any_of(
              this->Internals->RemoteCropInteractions.begin(),
              this->Internals->RemoteCropInteractions.end(),
              [&](const vtkInternals::RemoteCropInteraction& interaction)
              {
                return interaction.Active && interaction.Widget == it->second;
              });
            if (isBeingDraggedInXR || pvMTime < GetXRPlaneMTime(it->second))
            {
              SetParaViewPlaneInfo(widgetRep, repOrigin, repNormal);
              widgetRep->GetWidget()->InvokeEvent(vtkCommand::InteractionEvent, nullptr);
              ApplyUncheckedPlaneToFilters(this->Helper->GetSMView());
              this->Helper->SetNeedStillRender(true);
            }
            else
            {
              SetXRPlaneOriginNormal(it->second, pvOrigin, pvNormal);
            }
          }
        }
      }
      it++;
    }
  }
}
