#include "SObjectList.h"
#include "FusionDataset.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SScrollBar.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Views/SHeaderRow.h"
#include "Widgets/Views/STableRow.h"
#include "Styling/CoreStyle.h"

namespace
{
	/** Same class colours as the boxes in the video. */
	FLinearColor ObjectClassColor(const FString& Class)
	{
		if (Class == TEXT("Car")) return FLinearColor(FColor(255, 165, 0));
		if (Class == TEXT("Truck")) return FLinearColor(FColor(255, 90, 0));
		if (Class == TEXT("Bus")) return FLinearColor(FColor(230, 40, 40));
		if (Class == TEXT("Pedestrian")) return FLinearColor(FColor(80, 170, 255));
		if (Class == TEXT("Bicycle") || Class == TEXT("Motorbike")) return FLinearColor(FColor(190, 110, 255));
		return FLinearColor(FColor(225, 225, 225));
	}

	/** "PMOCT_Car" -> "Car", "MS_Moving" -> "Moving" */
	FString WithoutEnumPrefix(const FString& Value)
	{
		int32 Index = INDEX_NONE;
		return Value.FindChar(TEXT('_'), Index) ? Value.RightChop(Index + 1) : Value;
	}

	class SObjectListRow : public SMultiColumnTableRow<FObjectListItemPtr>
	{
	public:
		SLATE_BEGIN_ARGS(SObjectListRow) {}
		SLATE_ARGUMENT(FObjectListItemPtr, Item)
		SLATE_ATTRIBUTE(int32, SelectedId)
		SLATE_EVENT(FOnObjectRowClicked, OnObjectClicked)
		SLATE_END_ARGS()

		void Construct(const FArguments& InArgs, const TSharedRef<STableViewBase>& OwnerTable)
		{
			Item = InArgs._Item;
			SelectedId = InArgs._SelectedId;
			OnObjectClicked = InArgs._OnObjectClicked;
			SMultiColumnTableRow<FObjectListItemPtr>::Construct(FSuperRowType::FArguments(), OwnerTable);
		}

		virtual TSharedRef<SWidget> GenerateWidgetForColumn(const FName& ColumnName) override
		{
			const int32 Index = FCString::Atoi(*ColumnName.ToString().RightChop(1));   // columns are named C0, C1, ...
			const FObjectListItemPtr RowItem = Item;
			const TAttribute<int32> Selected = SelectedId;
			return SNew(SBorder)
				.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
				.BorderBackgroundColor_Lambda([RowItem, Selected]()
				{
					return FSlateColor(RowItem->Id >= 0 && RowItem->Id == Selected.Get(-1) ? FLinearColor(0.20f, 0.18f, 0.f, 1.f) : FLinearColor(0.f, 0.f, 0.f, 0.f));
				})
				.Padding(FMargin(6.f, 2.f))
				[
					SNew(STextBlock)
					.Font(FCoreStyle::GetDefaultFontStyle("Regular", 10))
					.Text_Lambda([RowItem, Index]() { return FText::FromString(RowItem->Cells.IsValidIndex(Index) ? RowItem->Cells[Index] : FString()); })
					.ColorAndOpacity_Lambda([RowItem]() { return FSlateColor(RowItem->Color); })
				];
		}

		virtual FReply OnMouseButtonDown(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override
		{
			if (MouseEvent.GetEffectingButton() == EKeys::LeftMouseButton && Item.IsValid())
			{
				OnObjectClicked.ExecuteIfBound(Item->Id);
				return FReply::Handled();
			}
			return FReply::Unhandled();
		}

		virtual FCursorReply OnCursorQuery(const FGeometry& MyGeometry, const FPointerEvent& CursorEvent) const override
		{
			return FCursorReply::Cursor(EMouseCursor::Hand);
		}

	private:
		FObjectListItemPtr Item;
		TAttribute<int32> SelectedId;
		FOnObjectRowClicked OnObjectClicked;
	};
}

void SObjectList::Construct(const FArguments& InArgs)
{
	Data = InArgs._Dataset;
	SelectedId = InArgs._SelectedId;
	OnObjectClicked = InArgs._OnObjectClicked;

	const TSharedRef<SHeaderRow> Header = SNew(SHeaderRow);
	const TCHAR* Names[] = { TEXT("ID"), TEXT("Class"), TEXT("Distance [m]"), TEXT("x [m]"), TEXT("y [m]"), TEXT("vx [m/s]"), TEXT("vy [m/s]"), TEXT("Movement"), TEXT("Sensors") };
	const float Widths[] = { 0.7f, 1.4f, 1.2f, 1.f, 1.f, 1.f, 1.f, 1.3f, 1.8f };
	for (int32 i = 0; i < (int32)UE_ARRAY_COUNT(Names); ++i)
	{
		Header->AddColumn(SHeaderRow::Column(FName(*FString::Printf(TEXT("C%d"), i)))
			.DefaultLabel(FText::FromString(Names[i]))
			.FillWidth(Widths[i]));
	}
	// Own scroll bar next to the list, always visible (the built-in one hides itself).
	const TSharedRef<SScrollBar> ScrollBar = SNew(SScrollBar)
		.Orientation(Orient_Vertical)
		.AlwaysShowScrollbar(true)
		.Thickness(FVector2D(10.f, 10.f));

	ChildSlot
	[
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(4.f, 4.f, 4.f, 4.f)
		[
			SNew(STextBlock).Font(FCoreStyle::GetDefaultFontStyle("Bold", 11))
			.Text_Lambda([this]()
			{
				return FText::FromString(FString::Printf(TEXT("Fused objects (PMOI)   cycle %d   %d objects, nearest first   (click a row to inspect it)"), Cycle, Items.Num()));
			})
		]
		+ SVerticalBox::Slot().FillHeight(1.f)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().FillWidth(1.f)
			[
				SAssignNew(List, SListView<FObjectListItemPtr>)
				.ListItemsSource(&Items)
				.OnGenerateRow(this, &SObjectList::OnGenerateRow)
				.SelectionMode(ESelectionMode::None)
				.HeaderRow(Header)
				.ExternalScrollbar(ScrollBar)
			]
			+ SHorizontalBox::Slot().AutoWidth()
			[
				ScrollBar
			]
		]
	];
}

void SObjectList::SetFrame(int32 Frame)
{
	if (!Data.IsValid() || !Data->Frames.IsValidIndex(Frame)) return;
	const FFusionFrame& F = Data->Frames[Frame];
	Cycle = F.Cycle;

	const auto Number = [](const FFusionObject& O, int32 Col) { return O.Values.IsValidIndex(Col) ? FCString::Atof(*O.Values[Col]) : 0.f; };
	const auto Value = [](const FFusionObject& O, int32 Col) { return O.Values.IsValidIndex(Col) ? O.Values[Col] : FString(); };
	const auto Distance = [&Number](const FFusionObject& O)
	{
		return FVector2D(Number(O, FFusionDataset::PmoiCol_X), Number(O, FFusionDataset::PmoiCol_Y)).Size();
	};
	TArray<TPair<float, int32>> Order;                 // distance, index in F.Objects
	for (int32 i = 0; i < F.Objects.Num(); ++i)
	{
		Order.Add(TPair<float, int32>(Distance(F.Objects[i]), i));
	}
	Order.Sort([](const TPair<float, int32>& A, const TPair<float, int32>& B) { return A.Key < B.Key; });

	const bool bCountChanged = Items.Num() != Order.Num();
	while (Items.Num() < Order.Num()) { Items.Add(MakeShared<FObjectListItem>()); }
	Items.SetNum(Order.Num());
	for (int32 r = 0; r < Order.Num(); ++r)
	{
		const FFusionObject& O = F.Objects[Order[r].Value];
		const FString Class = WithoutEnumPrefix(Value(O, FFusionDataset::PmoiCol_Class));
		FObjectListItem& Item = *Items[r];
		Item.Id = O.Id;
		Item.Color = ObjectClassColor(Class);
		Item.Cells = { FString::FromInt(O.Id), Class, FString::Printf(TEXT("%.1f"), Order[r].Key),
			FString::Printf(TEXT("%.1f"), Number(O, FFusionDataset::PmoiCol_X)), FString::Printf(TEXT("%.1f"), Number(O, FFusionDataset::PmoiCol_Y)),
			FString::Printf(TEXT("%.1f"), Number(O, FFusionDataset::PmoiCol_Vx)), FString::Printf(TEXT("%.1f"), Number(O, FFusionDataset::PmoiCol_Vy)),
			WithoutEnumPrefix(Value(O, FFusionDataset::PmoiCol_Movement)), Value(O, FFusionDataset::PmoiCol_Sensors) };
	}
	if (bCountChanged && List.IsValid()) { List->RequestListRefresh(); }
}

TSharedRef<ITableRow> SObjectList::OnGenerateRow(FObjectListItemPtr Item, const TSharedRef<STableViewBase>& OwnerTable)
{
	return SNew(SObjectListRow, OwnerTable).Item(Item).SelectedId(SelectedId).OnObjectClicked(OnObjectClicked);
}
