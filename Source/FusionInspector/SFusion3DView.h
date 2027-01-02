#pragma once
#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"
#include "Widgets/SLeafWidget.h"
#include "Styling/SlateBrush.h"
#include "UObject/WeakObjectPtrTemplates.h"
#include "UObject/StrongObjectPtr.h"
#include "Engine/Texture2D.h"
#include "Fusion3DScene.h"

class FFusionDataset;

DECLARE_DELEGATE_OneParam(FOnObjectPicked3D, int32 /*ObjectId, -1 = none*/);

/** Orbit camera and draw options of the 3D view, shared by its toolbar and its viewport. */
struct FFusion3DViewState
{
	FVector Target = FVector(2600.f, 0.f, 0.f);   // UE cm
	float Yaw = 0.f, Pitch = -17.f, Distance = 7200.f, Fov = 42.f;
	bool bFollow = false;                          // keep the selected object at the orbit centre
	FScene3DOptions Options;
	void Chase()  { Target = FVector(2600.f, 0.f, 0.f); Yaw = 0.f; Pitch = -17.f; Distance = 7200.f; Fov = 42.f; }
	void Top()    { Target = FVector(1000.f, 0.f, 0.f); Yaw = 0.f; Pitch = -89.5f; Distance = 9500.f; Fov = 70.f; }
};

/** The viewport: paints the picture, labels and HUD; mouse = orbit / pan / zoom / pick. */
class SFusion3DViewport : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SFusion3DViewport) {}
	SLATE_ARGUMENT(TWeakObjectPtr<AFusion3DScene>, Scene)
	SLATE_ARGUMENT(TSharedPtr<FFusion3DViewState>, State)
	SLATE_ATTRIBUTE(int32, Frame)
	SLATE_ATTRIBUTE(int32, SelectedId)
	SLATE_EVENT(FOnObjectPicked3D, OnObjectPicked)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);

	virtual void Tick(const FGeometry& AllottedGeometry, const double InCurrentTime, const float InDeltaTime) override;
	virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
		FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const override;
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(640.f, 360.f); }
	virtual FReply OnMouseButtonDown(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override;
	virtual FReply OnMouseButtonUp(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override;
	virtual FReply OnMouseMove(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override;
	virtual FReply OnMouseWheel(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override;
	virtual FReply OnMouseButtonDoubleClick(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override;
	virtual FCursorReply OnCursorQuery(const FGeometry& MyGeometry, const FPointerEvent& CursorEvent) const override;

private:
	int32 PickAt(const FGeometry& Geometry, const FVector2D& LocalPos) const;

	TWeakObjectPtr<AFusion3DScene> Scene;
	TSharedPtr<FFusion3DViewState> State;
	TAttribute<int32> Frame, SelectedId;
	FOnObjectPicked3D OnObjectPicked;

	FSlateBrush WhiteBrush;                         // plain white texture for the triangles of BuildDrivePicture()
	TStrongObjectPtr<UTexture2D> WhiteTexture;
	// change detection for Rebuild
	int32 BuiltFrame = -1, BuiltSelected = -2;
	FScene3DOptions BuiltOptions;
	bool bBuilt = false;
	// mouse
	bool bDragging = false;
	FKey DragButton;
	FVector2D PressPos = FVector2D::ZeroVector, LastPos = FVector2D::ZeroVector;
	float DragDistance = 0.f;
};

/**
 * "3D view" of the inspector (left pane): the cycle as a driver display around the ego vehicle. Road markings, driven path
 * (yellow = gap to the next vehicle too small), the fused objects (PMOI) as vehicle shapes, speed and lane-departure warning.
 */
class SFusion3DView : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SFusion3DView) {}
	SLATE_ARGUMENT(TWeakObjectPtr<AFusion3DScene>, Scene)
	SLATE_ATTRIBUTE(int32, Frame)
	SLATE_ATTRIBUTE(int32, SelectedId)
	SLATE_EVENT(FOnObjectPicked3D, OnObjectPicked)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);

private:
	TWeakObjectPtr<AFusion3DScene> Scene;
	TSharedPtr<FFusion3DViewState> State;
};
