#include "SFusion3DView.h"
#include "Fusion3DScene.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Layout/SBox.h"

#define LOCTEXT_NAMESPACE "Fusion3DView"

namespace
{
	FSlateFontInfo V3Font(int32 Size, const char* Face = "Regular") { return FCoreStyle::GetDefaultFontStyle(Face, Size); }
	const FLinearColor V3Dim(0.62f, 0.62f, 0.65f);
}

// ================================================================ viewport

void SFusion3DViewport::Construct(const FArguments& InArgs)
{
	Scene = InArgs._Scene;
	State = InArgs._State;
	Frame = InArgs._Frame;
	SelectedId = InArgs._SelectedId;
	WindowCycles = InArgs._WindowCycles;
	ChosenRows = InArgs._ChosenRows;
	OnObjectPicked = InArgs._OnObjectPicked;
	Brush.DrawAs = ESlateBrushDrawType::NoDrawType;
}

void SFusion3DViewport::Tick(const FGeometry& AllottedGeometry, const double InCurrentTime, const float InDeltaTime)
{
	SLeafWidget::Tick(AllottedGeometry, InCurrentTime, InDeltaTime);
	AFusion3DScene* S = Scene.Get();
	if (!S || !State.IsValid()) return;

	// Redraw the scene only when something it shows changed.
	const int32 F = Frame.Get(), Sel = SelectedId.Get(), W = WindowCycles.Get();
	const TArray<int32> Rows = ChosenRows.Get();
	if (!bBuilt || F != BuiltFrame || Sel != BuiltSelected || W != BuiltWindow || Rows != BuiltRows || !(State->Options == BuiltOptions))
	{
		S->Rebuild(F, Sel, W, Rows, State->Options);
		BuiltFrame = F; BuiltSelected = Sel; BuiltWindow = W; BuiltRows = Rows; BuiltOptions = State->Options; bBuilt = true;
	}
	FVector Center;
	if (State->bFollow && Sel >= 0 && S->GetObjectCenter(Sel, Center))
	{
		State->Target = FMath::VInterpTo(State->Target, Center, InDeltaTime, 8.f);
	}

	S->SetView(State->Target, State->Yaw, State->Pitch, State->Distance, State->Fov);
	const FVector2D Px = AllottedGeometry.GetLocalSize() * AllottedGeometry.Scale;
	S->Capture(FIntPoint(FMath::RoundToInt(Px.X), FMath::RoundToInt(Px.Y)));   // only while this widget is visible (ticked)

	Brush.SetResourceObject(S->GetRenderTarget());
	Brush.ImageSize = AllottedGeometry.GetLocalSize();
	Brush.DrawAs = S->GetRenderTarget() ? ESlateBrushDrawType::Image : ESlateBrushDrawType::NoDrawType;
}

int32 SFusion3DViewport::OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
	FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const
{
	const FVector2D Size = AllottedGeometry.GetLocalSize();
	const FSlateBrush* White = FCoreStyle::Get().GetBrush("WhiteBrush");
	FSlateDrawElement::MakeBox(OutDrawElements, LayerId, AllottedGeometry.ToPaintGeometry(), White, ESlateDrawEffect::None, FLinearColor(0.012f, 0.014f, 0.018f));

	const AFusion3DScene* S = Scene.Get();
	if (!S)
	{
		FSlateDrawElement::MakeText(OutDrawElements, LayerId + 1, AllottedGeometry.ToPaintGeometry(FVector2D(12.f, 12.f), FVector2D(600.f, 20.f)),
			FString(TEXT("3D scene not available")), V3Font(11, "Bold"), ESlateDrawEffect::None, V3Dim);
		return LayerId + 1;
	}
	if (Brush.DrawAs != ESlateBrushDrawType::NoDrawType)
	{
		// Scene captures do not write a meaningful alpha: draw the colour only.
		FSlateDrawElement::MakeBox(OutDrawElements, LayerId + 1, AllottedGeometry.ToPaintGeometry(), &Brush, ESlateDrawEffect::IgnoreTextureAlpha, FLinearColor::White);
	}

	// Labels at projected 3D points
	const int32 TextLayer = LayerId + 2;
	for (const FScene3DLabel& L : S->GetLabels())
	{
		if (L.Text.IsEmpty()) continue;
		FVector2D UV;
		if (!S->Project(L.World, UV)) continue;
		const FVector2D P = UV * Size;
		if (P.X < -50.f || P.Y < -20.f || P.X > Size.X || P.Y > Size.Y) continue;
		const bool bObject = L.ObjectId >= 0;
		FSlateDrawElement::MakeText(OutDrawElements, TextLayer, AllottedGeometry.ToPaintGeometry(P + FVector2D(3.f, -16.f), FVector2D(220.f, 18.f)),
			L.Text, V3Font(bObject ? 9 : 8, bObject ? "Bold" : "Regular"), ESlateDrawEffect::None, L.Color);
	}

	// HUD
	const int32 HudLayer = LayerId + 3;
	FSlateDrawElement::MakeText(OutDrawElements, HudLayer, AllottedGeometry.ToPaintGeometry(FVector2D(10.f, 8.f), FVector2D(Size.X - 20.f, 18.f)),
		S->GetInfoText(), V3Font(10, "Bold"), ESlateDrawEffect::None, FLinearColor(0.9f, 0.9f, 0.92f));
	FSlateDrawElement::MakeText(OutDrawElements, HudLayer, AllottedGeometry.ToPaintGeometry(FVector2D(10.f, 28.f), FVector2D(Size.X - 20.f, 16.f)),
		FString(TEXT("Radar Doppler (over ground):  blue = approaching   red = receding   grey = static     white = linked to the selected object     green = nuScenes ground truth")),
		V3Font(8), ESlateDrawEffect::None, V3Dim);
	FSlateDrawElement::MakeText(OutDrawElements, HudLayer, AllottedGeometry.ToPaintGeometry(FVector2D(10.f, Size.Y - 22.f), FVector2D(Size.X - 20.f, 16.f)),
		FString(TEXT("Left drag: orbit   Right / middle drag: pan   Wheel: zoom   Click: select object   Double-click: orbit around it")),
		V3Font(8), ESlateDrawEffect::None, V3Dim);
	return HudLayer;
}

int32 SFusion3DViewport::PickAt(const FGeometry& Geometry, const FVector2D& LocalPos) const
{
	const AFusion3DScene* S = Scene.Get();
	if (!S) return -1;
	const FVector2D Size = Geometry.GetLocalSize();
	int32 Best = -1;
	float BestD = 30.f;                    // px
	for (const FScene3DLabel& L : S->GetLabels())
	{
		if (L.ObjectId < 0) continue;
		FVector Center;
		if (!S->GetObjectCenter(L.ObjectId, Center)) continue;
		for (const FVector& W : { Center, L.World })
		{
			FVector2D UV;
			if (!S->Project(W, UV)) continue;
			const float D = FVector2D::Distance(UV * Size, LocalPos);
			if (D < BestD) { BestD = D; Best = L.ObjectId; }
		}
	}
	return Best;
}

FReply SFusion3DViewport::OnMouseButtonDown(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent)
{
	bDragging = true;
	DragButton = MouseEvent.GetEffectingButton();
	PressPos = LastPos = MyGeometry.AbsoluteToLocal(MouseEvent.GetScreenSpacePosition());
	DragDistance = 0.f;
	return FReply::Handled().CaptureMouse(SharedThis(this));
}

FReply SFusion3DViewport::OnMouseMove(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent)
{
	if (!bDragging || !HasMouseCapture() || !State.IsValid()) return FReply::Unhandled();
	const FVector2D Pos = MyGeometry.AbsoluteToLocal(MouseEvent.GetScreenSpacePosition());
	const FVector2D D = Pos - LastPos;
	LastPos = Pos;
	DragDistance += D.Size();
	if (DragButton == EKeys::LeftMouseButton)
	{
		State->Yaw += D.X * 0.3f;
		State->Pitch = FMath::Clamp(State->Pitch - D.Y * 0.3f, -89.5f, 15.f);
	}
	else
	{
		// pan in the ground plane, scaled with the distance
		const FRotator YawOnly(0.f, State->Yaw, 0.f);
		const float K = State->Distance * 0.0015f;
		State->Target += (-YawOnly.RotateVector(FVector::RightVector) * D.X + YawOnly.RotateVector(FVector::ForwardVector) * D.Y) * K;
		State->bFollow = false;
	}
	return FReply::Handled();
}

FReply SFusion3DViewport::OnMouseButtonUp(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent)
{
	if (!bDragging) return FReply::Unhandled();
	bDragging = false;
	if (DragButton == EKeys::LeftMouseButton && DragDistance < 4.f)
	{
		OnObjectPicked.ExecuteIfBound(PickAt(MyGeometry, MyGeometry.AbsoluteToLocal(MouseEvent.GetScreenSpacePosition())));
	}
	return FReply::Handled().ReleaseMouseCapture();
}

FReply SFusion3DViewport::OnMouseButtonDoubleClick(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent)
{
	AFusion3DScene* S = Scene.Get();
	if (!S || !State.IsValid()) return FReply::Unhandled();
	const int32 Id = PickAt(MyGeometry, MyGeometry.AbsoluteToLocal(MouseEvent.GetScreenSpacePosition()));
	FVector Center;
	if (Id >= 0 && S->GetObjectCenter(Id, Center))
	{
		State->Target = Center;
		State->Distance = FMath::Min(State->Distance, 2000.f);
		OnObjectPicked.ExecuteIfBound(Id);
	}
	return FReply::Handled();
}

FReply SFusion3DViewport::OnMouseWheel(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent)
{
	if (!State.IsValid()) return FReply::Unhandled();
	State->Distance = FMath::Clamp(State->Distance * FMath::Pow(0.88f, MouseEvent.GetWheelDelta()), 300.f, 30000.f);
	return FReply::Handled();
}

FCursorReply SFusion3DViewport::OnCursorQuery(const FGeometry& MyGeometry, const FPointerEvent& CursorEvent) const
{
	return FCursorReply::Cursor(bDragging ? EMouseCursor::GrabHandClosed : EMouseCursor::Crosshairs);
}

// ================================================================ panel with toolbar

TSharedRef<SWidget> SFusion3DView::MakeToggle(const FText& Label, const FText& Tip, bool FScene3DOptions::* Member)
{
	TSharedPtr<FFusion3DViewState> S = State;
	return SNew(SCheckBox)
		.IsFocusable(false)
		.ToolTipText(Tip)
		.IsChecked_Lambda([S, Member]() { return S->Options.*Member ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
		.OnCheckStateChanged_Lambda([S, Member](ECheckBoxState NewState) { S->Options.*Member = NewState == ECheckBoxState::Checked; })
		[
			SNew(STextBlock).Font(V3Font(9)).Text(Label)
		];
}

void SFusion3DView::Construct(const FArguments& InArgs)
{
	Scene = InArgs._Scene;
	State = MakeShared<FFusion3DViewState>();
	TSharedPtr<FFusion3DViewState> S = State;
	TWeakObjectPtr<AFusion3DScene> WeakScene = Scene;

	auto Button = [](const FText& Label, const FText& Tip, TFunction<void()> OnClick) -> TSharedRef<SWidget>
	{
		return SNew(SButton).IsFocusable(false).ToolTipText(Tip)
			.OnClicked_Lambda([OnClick]() { OnClick(); return FReply::Handled(); })
			[
				SNew(STextBlock).Font(V3Font(9, "Bold")).Text(Label)
			];
	};

	ChildSlot
	[
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0.f, 0.f, 0.f, 3.f)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().Padding(2.f, 0.f)
			[ Button(LOCTEXT("Chase", "Chase"), LOCTEXT("ChaseTip", "View from behind and above the ego vehicle"), [S]() { S->Chase(); S->bFollow = false; }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(2.f, 0.f)
			[ Button(LOCTEXT("Top", "Top"), LOCTEXT("TopTip", "Bird's-eye view, forward = up (like the BEV video)"), [S]() { S->Top(); S->bFollow = false; }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(2.f, 0.f)
			[
				Button(LOCTEXT("Cam", "CAM_FRONT"), LOCTEXT("CamTip", "Look through the front camera (same field of view)"), [S, WeakScene]()
				{
					FVector Pos; float Yaw = 0.f;
					if (WeakScene.IsValid() && WeakScene->GetCameraView(0, Pos, Yaw))
					{
						S->Distance = 1000.f; S->Yaw = Yaw; S->Pitch = 0.f; S->Fov = 64.6f; S->bFollow = false;
						S->Target = Pos + FRotator(0.f, Yaw, 0.f).Vector() * S->Distance;
					}
				})
			]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(8.f, 0.f, 10.f, 0.f)
			[
				SNew(SCheckBox).IsFocusable(false)
				.ToolTipText(LOCTEXT("FollowTip", "Keep the selected object at the centre of the orbit"))
				.IsChecked_Lambda([S]() { return S->bFollow ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
				.OnCheckStateChanged_Lambda([S](ECheckBoxState NewState) { S->bFollow = NewState == ECheckBoxState::Checked; if (!S->bFollow) { S->Fov = 70.f; } })
				[ SNew(STextBlock).Font(V3Font(9)).Text(LOCTEXT("Follow", "Follow selected")) ]
			]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
			[ MakeToggle(LOCTEXT("Lidar", "LiDAR"), LOCTEXT("LidarTip", "LIDAR_TOP sweep of the cycle (voxel-downsampled)"), &FScene3DOptions::bLidar) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
			[ MakeToggle(LOCTEXT("Intensity", "Intensity"), LOCTEXT("IntensityTip", "Colour LiDAR points by intensity instead of height"), &FScene3DOptions::bLidarIntensity) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
			[ MakeToggle(LOCTEXT("Det", "Detections"), LOCTEXT("DetTip", "Rows of the detection tables in the detection window (radar, BEVFusion, camera)"), &FScene3DOptions::bDetections) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
			[ MakeToggle(LOCTEXT("Gt", "Ground truth"), LOCTEXT("GtTip", "nuScenes annotations, interpolated between the 2 Hz keyframes"), &FScene3DOptions::bGroundTruth) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
			[ MakeToggle(LOCTEXT("Frustum", "Frustums"), LOCTEXT("FrustumTip", "Fields of view of the 6 cameras (6 m deep)"), &FScene3DOptions::bFrustums) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
			[ MakeToggle(LOCTEXT("Labels", "Labels"), LOCTEXT("LabelsTip", "Object IDs, ranges, camera names"), &FScene3DOptions::bLabels) ]
		]
		+ SVerticalBox::Slot().FillHeight(1.f)
		[
			SNew(SFusion3DViewport)
			.Scene(Scene)
			.State(State)
			.Frame(InArgs._Frame)
			.SelectedId(InArgs._SelectedId)
			.WindowCycles(InArgs._WindowCycles)
			.ChosenRows(InArgs._ChosenRows)
			.OnObjectPicked(InArgs._OnObjectPicked)
		]
	];
}

#undef LOCTEXT_NAMESPACE
