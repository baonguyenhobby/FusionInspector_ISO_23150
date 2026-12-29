#pragma once
#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"
#include "Widgets/SLeafWidget.h"
#include "Styling/SlateBrush.h"
#include "UObject/WeakObjectPtrTemplates.h"
#include "Fusion3DScene.h"

class FFusionDataset;

DECLARE_DELEGATE_OneParam(FOnObjectPicked3D, int32 /*ObjectId, -1 = none*/);

/** Orbit camera and draw options of the 3D view, shared by its toolbar and its viewport. */
struct FFusion3DViewState
{
	FVector Target = FVector(1500.f, 0.f, 0.f);   // UE cm
	float Yaw = 0.f, Pitch = -20.f, Distance = 3500.f, Fov = 70.f;
	bool bFollow = false;                          // keep the selected object at the orbit centre
	FScene3DOptions Options;
	void Chase()  { Target = FVector(1500.f, 0.f, 0.f); Yaw = 0.f; Pitch = -20.f; Distance = 3500.f; Fov = 70.f; }
	void Top()    { Target = FVector(1000.f, 0.f, 0.f); Yaw = 0.f; Pitch = -89.5f; Distance = 9500.f; Fov = 70.f; }
};

/** The viewport: shows the scene capture, labels and HUD; mouse = orbit / pan / zoom / pick. */
class SFusion3DViewport : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SFusion3DViewport) {}
	SLATE_ARGUMENT(TWeakObjectPtr<AFusion3DScene>, Scene)
	SLATE_ARGUMENT(TSharedPtr<FFusion3DViewState>, State)
	SLATE_ATTRIBUTE(int32, Frame)
	SLATE_ATTRIBUTE(int32, SelectedId)
	SLATE_ATTRIBUTE(int32, WindowCycles)
	SLATE_ATTRIBUTE(TArray<int32>, ChosenRows)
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
	TAttribute<int32> Frame, SelectedId, WindowCycles;
	TAttribute<TArray<int32>> ChosenRows;
	FOnObjectPicked3D OnObjectPicked;

	FSlateBrush Brush;
	// change detection for Rebuild
	int32 BuiltFrame = -1, BuiltSelected = -2, BuiltWindow = -1;
	TArray<int32> BuiltRows;
	FScene3DOptions BuiltOptions;
	bool bBuilt = false;
	// mouse
	bool bDragging = false;
	FKey DragButton;
	FVector2D PressPos = FVector2D::ZeroVector, LastPos = FVector2D::ZeroVector;
	float DragDistance = 0.f;
};

/**
 * "3D view" of the inspector (left pane): the cycle drawn in 3D around the ego vehicle.
 * LiDAR sweep (colour = height or intensity), fused PMOI objects as translucent boxes with heading,
 * velocity (x 0.7 s) and ID, radar detections coloured by Doppler (radial velocity over ground:
 * blue approaching, red receding, grey static), BEVFusion boxes, camera detections as rays,
 * nuScenes ground truth (green), camera frustums. Detections linked to the selected object are white.
 */
class SFusion3DView : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SFusion3DView) {}
	SLATE_ARGUMENT(TWeakObjectPtr<AFusion3DScene>, Scene)
	SLATE_ATTRIBUTE(int32, Frame)
	SLATE_ATTRIBUTE(int32, SelectedId)
	SLATE_ATTRIBUTE(int32, WindowCycles)
	SLATE_ATTRIBUTE(TArray<int32>, ChosenRows)
	SLATE_EVENT(FOnObjectPicked3D, OnObjectPicked)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);

private:
	TSharedRef<SWidget> MakeToggle(const FText& Label, const FText& Tip, bool FScene3DOptions::* Member);
	TWeakObjectPtr<AFusion3DScene> Scene;
	TSharedPtr<FFusion3DViewState> State;
};
