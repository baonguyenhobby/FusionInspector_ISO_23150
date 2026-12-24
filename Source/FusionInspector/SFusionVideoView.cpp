#include "SFusionVideoView.h"
#include "FusionDataset.h"
#include "MediaTexture.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"

void SFusionVideoView::Construct(const FArguments& InArgs)
{
	Dataset = InArgs._Dataset;
	Frame = InArgs._Frame;
	SelectedId = InArgs._SelectedId;
	ShowOverlay = InArgs._ShowOverlay;
	SelectedRows = InArgs._SelectedRows;
	OnVideoClicked = InArgs._OnVideoClicked;

	VideoBrush.DrawAs = ESlateBrushDrawType::Image;
	VideoBrush.SetResourceObject(InArgs._MediaTexture);
	VideoBrush.ImageSize = Dataset.IsValid() ? FVector2D(Dataset->VideoWidth, Dataset->VideoHeight) : FVector2D(1700, 900);
}

FVector2D SFusionVideoView::ComputeDesiredSize(float) const
{
	return VideoBrush.ImageSize * 0.5f;
}

void SFusionVideoView::ComputeFit(const FVector2D& LocalSize, FVector2D& OutOffset, float& OutScale) const
{
	const FVector2D V = VideoBrush.ImageSize;
	OutScale = FMath::Min(LocalSize.X / V.X, LocalSize.Y / V.Y);
	OutOffset = (LocalSize - V * OutScale) * 0.5f;
}

FVector2D SFusionVideoView::LocalToVideo(const FGeometry& Geometry, const FVector2D& ScreenPos) const
{
	FVector2D Offset; float Scale;
	ComputeFit(Geometry.GetLocalSize(), Offset, Scale);
	return (Geometry.AbsoluteToLocal(ScreenPos) - Offset) / FMath::Max(Scale, 1e-4f);
}

int32 SFusionVideoView::OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
	FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const
{
	const FSlateBrush* White = FCoreStyle::Get().GetBrush("WhiteBrush");
	const FVector2D LocalSize = AllottedGeometry.GetLocalSize();
	FVector2D Offset; float Scale;
	ComputeFit(LocalSize, Offset, Scale);

	// Background + video frame
	FSlateDrawElement::MakeBox(OutDrawElements, LayerId, AllottedGeometry.ToPaintGeometry(), White, ESlateDrawEffect::None, FLinearColor::Black);
	FSlateDrawElement::MakeBox(OutDrawElements, LayerId + 1, AllottedGeometry.ToPaintGeometry(Offset, VideoBrush.ImageSize * Scale),
		&VideoBrush, ESlateDrawEffect::None, FLinearColor::White);

	if (!Dataset.IsValid() || !ShowOverlay.Get(true))
	{
		return LayerId + 1;
	}
	const int32 F = Dataset->ClampFrame(Frame.Get(0));
	const FFusionFrame& Fr = Dataset->Frames[F];
	const auto ToLocal = [&](const FVector2D& Px) { return Offset + Px * Scale; };
	const FPaintGeometry Full = AllottedGeometry.ToPaintGeometry();
	const int32 OverlayLayer = LayerId + 2;

	auto DrawPoly = [&](const FFusionObject& O, const FLinearColor& C, float Thickness)
	{
		TArray<FVector2D> Pts;
		for (const FVector2D& P : O.Poly) { Pts.Add(ToLocal(P)); }
		if (Pts.Num() > 0)
		{
			const FVector2D First = Pts[0];   // copy first: Add() may reallocate and Pts[0] would dangle
			Pts.Add(First);
		}
		FSlateDrawElement::MakeLines(OutDrawElements, OverlayLayer, Full, Pts, ESlateDrawEffect::None, C, true, Thickness);
	};

	// Hover feedback
	if (HoveredId >= 0 && HoveredId != SelectedId.Get(-1))
	{
		if (const FFusionObject* O = Dataset->FindObject(F, HoveredId))
		{
			DrawPoly(*O, FLinearColor(1.f, 1.f, 1.f, 0.8f), 1.5f);
			FSlateDrawElement::MakeText(OutDrawElements, OverlayLayer, AllottedGeometry.ToPaintGeometry(ToLocal(O->Poly[0]) + FVector2D(6, -18), FVector2D(200, 20)),
				FString::Printf(TEXT("ID %d - click to inspect"), HoveredId), FCoreStyle::GetDefaultFontStyle("Bold", 10), ESlateDrawEffect::None, FLinearColor::White);
		}
	}

	const int32 Sel = SelectedId.Get(-1);
	if (Sel < 0)
	{
		return OverlayLayer;
	}
	const FLinearColor Yellow(1.f, 1.f, 0.f);   // pure yellow: distinct from the orange 'Car' boxes in the video
	const FLinearColor Cyan(0.f, 0.9f, 1.f);

	// Selected object outline (in this frame)
	if (const FFusionObject* O = Dataset->FindObject(F, Sel))
	{
		DrawPoly(*O, Yellow, 3.f);
		FSlateDrawElement::MakeText(OutDrawElements, OverlayLayer, AllottedGeometry.ToPaintGeometry(ToLocal(O->Center()) + FVector2D(14, 4), FVector2D(160, 20)),
			FString::Printf(TEXT("ID %d"), Sel), FCoreStyle::GetDefaultFontStyle("Bold", 11), ESlateDrawEffect::None, Yellow);
	}
	// Detections of every table that reference the selected object
	const TArray<int32> Chosen = SelectedRows.Get(TArray<int32>());
	for (const FVisItem& V : Fr.Vis)
	{
		if (!Dataset->Tables.IsValidIndex(V.Table)) continue;
		const FDetectionTable& T = Dataset->Tables[V.Table];
		if (!T.ObjectRef.IsValidIndex(V.Row) || T.ObjectRef[V.Row] != Sel || V.Pts.Num() == 0) continue;
		const bool bChosen = Chosen.IsValidIndex(V.Table) && Chosen[V.Table] == V.Row;
		switch (V.Kind)
		{
		case EVisKind::Point:
		{
			const FVector2D P = ToLocal(V.Pts[0]);
			if (bChosen)
			{
				FSlateDrawElement::MakeBox(OutDrawElements, OverlayLayer, AllottedGeometry.ToPaintGeometry(P - FVector2D(7, 7), FVector2D(14, 14)), White, ESlateDrawEffect::None, FLinearColor::White);
			}
			FSlateDrawElement::MakeBox(OutDrawElements, OverlayLayer, AllottedGeometry.ToPaintGeometry(P - FVector2D(4, 4), FVector2D(8, 8)), White, ESlateDrawEffect::None, T.Color);
			break;
		}
		case EVisKind::Rect:
		{
			if (V.Pts.Num() < 2) break;
			const FVector2D A = ToLocal(V.Pts[0]), B = ToLocal(V.Pts[1]);
			TArray<FVector2D> Pts = { A, FVector2D(B.X, A.Y), B, FVector2D(A.X, B.Y), A };
			FSlateDrawElement::MakeLines(OutDrawElements, OverlayLayer, Full, Pts, ESlateDrawEffect::None, bChosen ? FLinearColor::White : T.Color, true, bChosen ? 4.f : 3.f);
			break;
		}
		case EVisKind::Polygon:
		{
			TArray<FVector2D> Pts;
			for (const FVector2D& P : V.Pts) { Pts.Add(ToLocal(P)); }
			const FVector2D First = Pts[0];
			Pts.Add(First);
			FSlateDrawElement::MakeLines(OutDrawElements, OverlayLayer + 1, Full, Pts, ESlateDrawEffect::None, bChosen ? FLinearColor::White : T.Color, true, bChosen ? 3.f : 2.f);
			break;
		}
		}
	}
	return OverlayLayer;
}

FReply SFusionVideoView::OnMouseButtonDown(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent)
{
	if (MouseEvent.GetEffectingButton() == EKeys::LeftMouseButton)
	{
		OnVideoClicked.ExecuteIfBound(LocalToVideo(MyGeometry, MouseEvent.GetScreenSpacePosition()));
		return FReply::Handled();
	}
	return FReply::Unhandled();
}

FReply SFusionVideoView::OnMouseMove(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent)
{
	HoveredId = Dataset.IsValid()
		? Dataset->PickObject(Dataset->ClampFrame(Frame.Get(0)), LocalToVideo(MyGeometry, MouseEvent.GetScreenSpacePosition()))
		: -1;
	return FReply::Unhandled();
}

void SFusionVideoView::OnMouseLeave(const FPointerEvent& MouseEvent)
{
	SLeafWidget::OnMouseLeave(MouseEvent);
	HoveredId = -1;
}

FCursorReply SFusionVideoView::OnCursorQuery(const FGeometry& MyGeometry, const FPointerEvent& CursorEvent) const
{
	return FCursorReply::Cursor(HoveredId >= 0 ? EMouseCursor::Hand : EMouseCursor::Default);
}
