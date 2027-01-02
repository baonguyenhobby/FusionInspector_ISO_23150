#include "SFusion3DView.h"
#include "Fusion3DScene.h"
#include "Engine/Texture2D.h"
#include "Framework/Application/SlateApplication.h"
#include "Rendering/SlateRenderer.h"
#include "Rendering/RenderingCommon.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SSpinBox.h"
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
	OnObjectPicked = InArgs._OnObjectPicked;
	SetClipping(EWidgetClipping::ClipToBounds);          // the picture contains shapes that reach beyond the widget

	UTexture2D* Texture = UTexture2D::CreateTransient(4, 4, PF_B8G8R8A8);
	if (Texture && Texture->PlatformData && Texture->PlatformData->Mips.Num() > 0)
	{
		FTexture2DMipMap& Mip = Texture->PlatformData->Mips[0];
		void* Dest = Mip.BulkData.Lock(LOCK_READ_WRITE);
		FMemory::Memset(Dest, 0xFF, 4 * 4 * 4);
		Mip.BulkData.Unlock();
		Texture->UpdateResource();
		WhiteTexture.Reset(Texture);
		WhiteBrush.SetResourceObject(Texture);
		WhiteBrush.ImageSize = FVector2D(4.f, 4.f);
	}
}

void SFusion3DViewport::Tick(const FGeometry& AllottedGeometry, const double InCurrentTime, const float InDeltaTime)
{
	SLeafWidget::Tick(AllottedGeometry, InCurrentTime, InDeltaTime);
	AFusion3DScene* S = Scene.Get();
	if (!S || !State.IsValid()) return;

	// Prepare the cycle only when something changed.
	const int32 F = Frame.Get(), Sel = SelectedId.Get();
	if (!bBuilt || F != BuiltFrame || Sel != BuiltSelected || !(State->Options == BuiltOptions))
	{
		S->Rebuild(F, Sel, State->Options);
		BuiltFrame = F; BuiltSelected = Sel; BuiltOptions = State->Options; bBuilt = true;
	}
	FVector Center;
	if (State->bFollow && Sel >= 0 && S->GetObjectCenter(Sel, Center))
	{
		State->Target = FMath::VInterpTo(State->Target, Center, InDeltaTime, 8.f);
	}

	S->SetView(State->Target, State->Yaw, State->Pitch, State->Distance, State->Fov);
	const FVector2D Px = AllottedGeometry.GetLocalSize() * AllottedGeometry.Scale;
	S->SetAspect(Px.X / FMath::Max(Px.Y, 1.f));
}

int32 SFusion3DViewport::OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
	FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const
{
	const FVector2D Size = AllottedGeometry.GetLocalSize();
	const FSlateBrush* White = FCoreStyle::Get().GetBrush("WhiteBrush");
	FSlateDrawElement::MakeBox(OutDrawElements, LayerId, AllottedGeometry.ToPaintGeometry(), White, ESlateDrawEffect::None, FLinearColor(0.012f, 0.014f, 0.018f));

	const AFusion3DScene* S = Scene.Get();
	if (!S || !State.IsValid())
	{
		FSlateDrawElement::MakeText(OutDrawElements, LayerId + 1, AllottedGeometry.ToPaintGeometry(FVector2D(12.f, 12.f), FVector2D(600.f, 20.f)),
			FString(TEXT("3D scene not available")), V3Font(11, "Bold"), ESlateDrawEffect::None, V3Dim);
		return LayerId + 1;
	}
	++LayerId;
	const FDriveFrame& Content = S->GetDriveFrame();
	const bool bNight = State->Options.bNight;

	// Orbit camera (UE, cm, left-handed) -> ISO 8855 (m, y to the left)
	const FVector Pos = State->Target - FRotator(State->Pitch, State->Yaw, 0.f).Vector() * State->Distance;
	FDriveCamera Camera;
	Camera.Pos = FVector(Pos.X, -Pos.Y, Pos.Z) * 0.01f;
	Camera.Yaw = -FMath::DegreesToRadians(State->Yaw);
	Camera.Pitch = FMath::DegreesToRadians(State->Pitch);
	Camera.FovH = FMath::DegreesToRadians(State->Fov);
	Camera.Size = Size;
	TArray<FDriveBatch> Picture;
	BuildDrivePicture(Content, Camera, bNight, Picture);

	const FSlateResourceHandle Handle = WhiteTexture.IsValid() ? FSlateApplication::Get().GetRenderer()->GetResourceHandle(WhiteBrush) : FSlateResourceHandle();
	if (Handle.IsValid())
	{
		const FSlateRenderTransform Transform = AllottedGeometry.ToPaintGeometry().GetAccumulatedRenderTransform();
		TArray<FSlateVertex> Vertices;
		TArray<SlateIndex> Indices;
		const auto Flush = [&]()
		{
			if (Indices.Num() > 0)
			{
				FSlateDrawElement::MakeCustomVerts(OutDrawElements, LayerId, Handle, Vertices, Indices, nullptr, 0, 0);
				++LayerId;
			}
			Vertices.Reset();
			Indices.Reset();
		};
		for (const FDriveBatch& B : Picture)
		{
			if (Vertices.Num() + B.V.Num() > 60000) { Flush(); }      // the triangles of one element are painted in order
			const int32 Base = Vertices.Num();
			for (const FDriveVertex& V : B.V)
			{
				// Slate vertex colours are linear
				FColor Color = FLinearColor(FColor((uint8)FMath::RoundToInt(V.C.R * 255.f), (uint8)FMath::RoundToInt(V.C.G * 255.f), (uint8)FMath::RoundToInt(V.C.B * 255.f))).ToFColor(false);
				Color.A = (uint8)FMath::RoundToInt(FMath::Clamp(V.C.A, 0.f, 1.f) * 255.f);
				Vertices.Add(FSlateVertex::Make<ESlateVertexRounding::Disabled>(Transform, V.P, FVector2D(0.5f, 0.5f), Color));
			}
			for (const int32 i : B.I) { Indices.Add((SlateIndex)(Base + i)); }
		}
		Flush();
	}

	const FLinearColor Ink = bNight ? FLinearColor(0.85f, 0.86f, 0.88f) : FLinearColor(0.05f, 0.055f, 0.065f);
	const FLinearColor InkDim = bNight ? FLinearColor(0.35f, 0.36f, 0.38f) : FLinearColor(0.20f, 0.21f, 0.23f);
	const auto Write = [&](const FString& Text, const FVector2D& At, int32 FontSize, bool bBold, const FLinearColor& Color)
	{
		FSlateDrawElement::MakeText(OutDrawElements, LayerId, AllottedGeometry.ToPaintGeometry(At, FVector2D(Size.X, 60.f)), Text,
			V3Font(FontSize, bBold ? "Bold" : "Regular"), ESlateDrawEffect::None, Color);
	};
	for (const FScene3DLabel& L : S->GetLabels())
	{
		FVector2D UV;
		if (L.Text.IsEmpty() || !S->Project(L.World, UV)) continue;
		Write(L.Text, UV * Size + FVector2D(-40.f, -18.f), 11, true, bNight ? FLinearColor(0.30f, 0.55f, 1.f) : L.Color);
	}
	// Gap to the next vehicle on the path, on a plate above it
	if (Content.Objects.IsValidIndex(Content.Lead))
	{
		const FDriveObject& Lead = Content.Objects[Content.Lead];
		FVector2D UV;
		if (S->Project(AFusion3DScene::ToUE(FVector(Lead.Pos.X, Lead.Pos.Y, Lead.H + 0.4f)), UV))
		{
			const FVector2D Plate(64.f, 24.f);
			const FVector2D At = UV * Size + FVector2D(-0.5f * Plate.X, Lead.bSelected ? -46.f : -28.f);
			FSlateDrawElement::MakeBox(OutDrawElements, LayerId, AllottedGeometry.ToPaintGeometry(At, Plate), White,
				ESlateDrawEffect::None, Content.bGapTooSmall ? FLinearColor(1.f, 0.60f, 0.f) : FLinearColor(0.008f, 0.009f, 0.011f));
			++LayerId;
			const FString Gap = FString::Printf(TEXT("%.0f m"), Content.LeadGap);
			Write(Gap, At + FVector2D(0.5f * (Plate.X - 9.5f * Gap.Len()), 2.f), 12, true, Content.bGapTooSmall ? FLinearColor(0.01f, 0.01f, 0.01f) : FLinearColor::White);
		}
	}
	// Lane departure: text on the orange field of BuildDrivePicture()
	if (Content.Departure != 0.f)
	{
		const float Wide = DriveAlertWidth * Size.X;
		const float Left = Content.Departure > 0.f ? 0.f : Size.X - Wide;
		const FString Line1 = Content.Departure > 0.f ? TEXT("Left lane") : TEXT("Right lane"), Line2 = TEXT("departure");
		Write(Line1, FVector2D(Left + 0.5f * (Wide - 9.f * Line1.Len()), 0.46f * Size.Y), 13, true, FLinearColor::White);
		Write(Line2, FVector2D(Left + 0.5f * (Wide - 9.f * Line2.Len()), 0.46f * Size.Y + 21.f), 13, true, FLinearColor::White);
	}
	if (Content.SpeedKmh >= 0.f)
	{
		const float SpeedX = (1.f - DriveAlertWidth) * Size.X - 110.f;      // left of the lane-departure field
		Write(FString::Printf(TEXT("%.0f"), Content.SpeedKmh), FVector2D(SpeedX, 8.f), 34, true, Ink);
		Write(TEXT("km/h"), FVector2D(SpeedX + 4.f, 62.f), 11, false, InkDim);
	}
	Write(S->GetInfoText(), FVector2D(10.f, 8.f), 10, true, InkDim);
	Write(Content.Strips.Num() > 0
		? TEXT("Lane markings: mapped from LiDAR reflectivity (whole recording)   Path: driven in the next 5 s, yellow = gap to the dark vehicle too small")
		: TEXT("No lane markings or driven path in this data set"), FVector2D(10.f, Size.Y - 20.f), 8, false, InkDim);
	return LayerId;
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
		State->Pitch = FMath::Clamp(State->Pitch - D.Y * 0.3f, -89.5f, -3.f);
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
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f, 10.f, 0.f)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0.f, 0.f, 4.f, 0.f)
				[
					SNew(STextBlock).Font(V3Font(9)).Text(LOCTEXT("Gap", "Min. gap [s]"))
					.ToolTipText(LOCTEXT("GapTip", "The path turns yellow if the gap to the next vehicle on it is smaller than 2 m + this time at the current speed"))
				]
				+ SHorizontalBox::Slot().AutoWidth()
				[
					SNew(SBox).WidthOverride(60.f)
					[
						SNew(SSpinBox<float>).MinValue(0.5f).MaxValue(4.f).Delta(0.1f)
						.Value_Lambda([S]() { return S->Options.GapTime; })
						.OnValueChanged_Lambda([S](float V) { S->Options.GapTime = V; })
					]
				]
			]
			+ SHorizontalBox::Slot().AutoWidth().Padding(2.f, 0.f)
			[ Button(LOCTEXT("Chase", "Chase"), LOCTEXT("ChaseTip", "View from behind and above the ego vehicle"), [S]() { S->Chase(); S->bFollow = false; }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(2.f, 0.f)
			[ Button(LOCTEXT("Top", "Top"), LOCTEXT("TopTip", "Bird's-eye view, forward = up (like the BEV video)"), [S]() { S->Top(); S->bFollow = false; }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(2.f, 0.f)
			[
				Button(LOCTEXT("Cam", "Front camera"), LOCTEXT("CamTip", "View from the position of the front camera"), [S, WeakScene]()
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
				.ToolTipText(LOCTEXT("FollowTip", "Keep the selected object in the centre; switching off returns to the chase view"))
				.IsChecked_Lambda([S]() { return S->bFollow ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
				.OnCheckStateChanged_Lambda([S](ECheckBoxState NewState) { S->bFollow = NewState == ECheckBoxState::Checked; if (!S->bFollow) { S->Chase(); } })
				[ SNew(STextBlock).Font(V3Font(9)).Text(LOCTEXT("Follow", "Follow selected")) ]
			]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
			[
				SNew(SCheckBox).IsFocusable(false)
				.ToolTipText(LOCTEXT("NightTip", "Dark colours"))
				.IsChecked_Lambda([S]() { return S->Options.bNight ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
				.OnCheckStateChanged_Lambda([S](ECheckBoxState NewState) { S->Options.bNight = NewState == ECheckBoxState::Checked; })
				[ SNew(STextBlock).Font(V3Font(9)).Text(LOCTEXT("Night", "Night colours")) ]
			]
		]
		+ SVerticalBox::Slot().FillHeight(1.f)
		[
			SNew(SFusion3DViewport)
			.Scene(Scene)
			.State(State)
			.Frame(InArgs._Frame)
			.SelectedId(InArgs._SelectedId)
			.OnObjectPicked(InArgs._OnObjectPicked)
		]
	];
}

#undef LOCTEXT_NAMESPACE
